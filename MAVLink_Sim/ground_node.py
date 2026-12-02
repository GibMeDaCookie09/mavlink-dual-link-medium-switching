"""
Ground node -- the GROUND side of the dual-link system.

Sits between the two radio links and a normal GCS application
(QGroundControl, Mission Planner, or this repo's telemetry_server.py):

Downlink (vehicle -> GCS): receives from both links, drops the duplicate copy
of anything that arrived on both (deduplicator.py), and forwards one clean
MAVLink stream to the GCS app (default udp 127.0.0.1:14550). The GCS app sees
an ordinary vehicle connection and doesn't know there are two radios.

Uplink (GCS -> vehicle): everything the GCS app sends back goes out on BOTH
links. Uplink is low-rate and it's the command path, so redundancy is worth
the bandwidth; the air side drops the duplicate before the flight controller.

Link probes: sends a small keepalive HEARTBEAT on each link (--probe-hz, own
system id, separate sequence counter per link). The interface manager uses
them to tell whether each link is alive and how lossy it is. Probes are never
forwarded to the flight controller.

Run (normally started for you by run_demo.py):
    python ground_node.py
"""

import argparse
import os
import select
import time

from mav import (command_name, is_vehicle_heartbeat, mavlink, mavutil, new_encoder, new_parser,
                 pack, parse, raw_bytes, result_name)
import sim_config as cfg
from deduplicator import PacketDeduplicator
from link_lora import LoraLink
from link_wifi import WifiLink
from netutil import ControlChannel, EventLog, StatusChannel, make_udp_socket, recv_all, safe_sendto

GCS_HEARTBEAT_LOST_S = 3.0
ALLOWED_COMMANDS = {"ARM": 1.0, "DISARM": 0.0}


class GroundNode:
    def __init__(self, args):
        self.args = args
        ip = args.bind_ip
        self.links = {
            "wifi": WifiLink((ip, args.wifi_port), (args.air_ip, args.air_wifi_port), simulate=False),
            "lora": LoraLink((ip, args.lora_port), (args.air_ip, args.air_lora_port), simulate=False),
        }
        self.gcs_sock = make_udp_socket(ip, args.gcs_bind_port)
        self.gcs_addr = (args.gcs_ip, args.gcs_port)
        self.dedup = PacketDeduplicator(args.dedup_window)
        self.parsers = {"wifi": new_parser(), "lora": new_parser(), "gcs": new_parser()}
        self.probe_encoders = {key: new_encoder(args.probe_sysid, cfg.PROBE_COMPID) for key in self.links}
        self.cmd_encoder = new_encoder(cfg.GCS_SYSID, cfg.GCS_COMPID)
        self.status = StatusChannel((args.dashboard_ip, args.status_port)) if args.status_port else None
        self.control = ControlChannel(ip, args.control_port) if args.control_port else None
        self.events = EventLog("ground", echo=not args.quiet)
        self.session = os.urandom(4).hex()
        self.started = time.monotonic()

        self.per_link = {key: {"last_rx": None, "vehicle_hb": None, "first_arrivals": 0}
                         for key in self.links}
        self.view = {"vehicle_hb": None, "position": None, "armed": None, "mode": "UNKNOWN",
                     "radio_link": None, "radio_link_t": None,
                     "target": (cfg.FC_SYSID, cfg.FC_COMPID)}
        self.last_ack = None
        self.gcs_app_seen = None
        self._vehicle_lost = True
        self.stats = {"downlink_unique": 0, "downlink_duplicates": 0, "forwarded_to_gcs": 0,
                      "uplink_from_gcs": 0, "uplink_injected": 0, "probes_sent": 0}

    def run(self):
        a = self.args
        self.events.add(f"Ground node up -- Wi-Fi :{a.wifi_port}, LoRa :{a.lora_port}, "
                        f"GCS app at udp {a.gcs_ip}:{a.gcs_port}")
        sockets = {self.links["wifi"].sock: "wifi", self.links["lora"].sock: "lora", self.gcs_sock: "gcs"}
        if self.control:
            sockets[self.control.sock] = "control"

        probe_period = 1.0 / a.probe_hz
        status_period = 1.0 / cfg.STATUS_HZ
        now = time.monotonic()
        next_probe, next_status = now, now
        while True:
            timeout = max(0.0, min(next_probe, next_status) - time.monotonic())
            readable, _, _ = select.select(list(sockets), [], [], timeout)
            now = time.monotonic()
            for sock in readable:
                kind = sockets[sock]
                if kind == "gcs":
                    self._on_gcs(now)
                elif kind == "control":
                    for cmd in self.control.poll():
                        self._on_control(cmd, now)
                else:
                    self._on_link_rx(kind, now)
            if now >= next_probe:
                self._send_probes(now)
                next_probe = now + probe_period
            if now >= next_status:
                self._check_vehicle_link(now)
                if self.status:
                    self.status.send(self._status(now))
                next_status = now + status_period

    # ---- downlink ----------------------------------------------------------------
    def _on_link_rx(self, key, now):
        link, state = self.links[key], self.per_link[key]
        for data in link.receive(now):
            state["last_rx"] = now
            for msg in parse(self.parsers[key], data):
                if is_vehicle_heartbeat(msg):
                    state["vehicle_hb"] = now
                if self.dedup.is_duplicate(raw_bytes(msg), now):
                    self.stats["downlink_duplicates"] += 1
                    continue
                self.stats["downlink_unique"] += 1
                state["first_arrivals"] += 1
                if safe_sendto(self.gcs_sock, raw_bytes(msg), self.gcs_addr):
                    self.stats["forwarded_to_gcs"] += 1
                self._inspect(msg, link, now)

    def _inspect(self, msg, link, now):
        t = msg.get_type()
        if t == "HEARTBEAT" and is_vehicle_heartbeat(msg):
            self.view["vehicle_hb"] = now
            self.view["target"] = (msg.get_srcSystem(), msg.get_srcComponent())
            self.view["armed"] = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            self.view["mode"] = mavutil.mode_string_v10(msg)
        elif t == "GLOBAL_POSITION_INT":
            self.view["position"] = now
        elif t == "COMMAND_ACK":
            ok = msg.result == mavlink.MAV_RESULT_ACCEPTED
            self.last_ack = {"command": command_name(msg.command), "result": result_name(msg.result),
                             "ok": ok, "via": link.name, "t": time.time()}
            self.events.add(f"COMMAND_ACK {command_name(msg.command)} -> {result_name(msg.result)} "
                            f"(first arrived via {link.name})", level="info" if ok else "warn")
        elif t == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="replace")
            self.events.add(f"Vehicle says: {text.rstrip(chr(0)).strip()}")
        elif t == "NAMED_VALUE_INT" and str(msg.name).rstrip("\x00") == "LINK":
            self.view["radio_link"] = "wifi" if msg.value == 0 else "lora"
            self.view["radio_link_t"] = now

    def _check_vehicle_link(self, now):
        hb = self.view["vehicle_hb"]
        lost = hb is None or now - hb > GCS_HEARTBEAT_LOST_S
        if lost and not self._vehicle_lost and hb is not None:
            self.events.add(f"GCS LOST the vehicle -- no HEARTBEAT on either link for "
                            f"{GCS_HEARTBEAT_LOST_S:.0f} s", level="alert")
        elif not lost and self._vehicle_lost:
            self.events.add("GCS receiving vehicle HEARTBEAT")
        self._vehicle_lost = lost

    # ---- uplink -----------------------------------------------------------------------
    def _on_gcs(self, now):
        for data, _addr in recv_all(self.gcs_sock):
            self.gcs_app_seen = now
            self.stats["uplink_from_gcs"] += 1
            for msg in parse(self.parsers["gcs"], data):
                if msg.get_type() == "COMMAND_LONG":
                    self.events.add(f"GCS app sent {command_name(msg.command)} -> both links")
            for link in self.links.values():
                link.send(data, now)

    def _on_control(self, cmd, now):
        if cmd.get("action") != "command" or cmd.get("command") not in ALLOWED_COMMANDS:
            return
        name = cmd["command"]
        target_sys, target_comp = self.view["target"]
        msg = self.cmd_encoder.command_long_encode(
            target_sys, target_comp, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            ALLOWED_COMMANDS[name], 0, 0, 0, 0, 0, 0)
        buf = pack(self.cmd_encoder, msg)
        for link in self.links.values():
            link.send(buf, now)
        self.stats["uplink_injected"] += 1
        self.events.add(f"Dashboard sent {name} -- same packet on Wi-Fi and LoRa")

    def _send_probes(self, now):
        for key, link in self.links.items():
            enc = self.probe_encoders[key]
            msg = enc.heartbeat_encode(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
                                       mavlink.MAV_STATE_ACTIVE)
            link.send(pack(enc, msg), now)
            self.stats["probes_sent"] += 1

    # ---- status ---------------------------------------------------------------------------
    def _status(self, now):
        def age(t):
            return None if t is None else round(now - t, 2)

        links = {}
        for key, link in self.links.items():
            state = self.per_link[key]
            rx_pps, rx_bps = link.rx_meter.rates(now)
            links[key] = {"name": link.name, "heard_age": age(state["last_rx"]),
                          "vehicle_hb_age": age(state["vehicle_hb"]),
                          "first_arrivals": state["first_arrivals"],
                          "rx_pkts": link.counters["rx_pkts"],
                          "rx_pps": round(rx_pps, 1), "rx_Bps": round(rx_bps)}
        radio_link = self.view["radio_link"]
        if self.view["radio_link_t"] is None or now - self.view["radio_link_t"] > 3.0:
            radio_link = None
        last_ack = None
        if self.last_ack:
            last_ack = {**self.last_ack, "age": round(time.time() - self.last_ack["t"], 1)}
        return {
            "node": "ground", "session": self.session, "t": time.time(),
            "uptime": round(now - self.started, 1),
            "links": links,
            "dedup": {"unique": self.dedup.unique, "duplicates": self.dedup.duplicates,
                      "window_s": self.args.dedup_window},
            "gcs": {"vehicle_hb_age": age(self.view["vehicle_hb"]),
                    "position_age": age(self.view["position"]),
                    "armed": self.view["armed"], "mode": self.view["mode"],
                    "radio_link": radio_link,
                    "app_connected": self.gcs_app_seen is not None and now - self.gcs_app_seen < 5.0,
                    "gcs_addr": f"{self.gcs_addr[0]}:{self.gcs_addr[1]}"},
            "last_ack": last_ack,
            "stats": self.stats,
            "events": self.events.recent(25),
        }


def parse_args(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--port-offset", type=int, default=0,
                     help="shift every default port by this amount (default: %(default)s)")
    known, _ = pre.parse_known_args(argv)
    P = cfg.ports(known.port_offset)

    p = argparse.ArgumentParser(description="Ground node (ground side of the dual-link system)",
                                parents=[pre])
    p.add_argument("--bind-ip", default=cfg.LOCALHOST)
    p.add_argument("--air-ip", default=cfg.LOCALHOST, help="IP of the interface manager (default: %(default)s)")
    p.add_argument("--wifi-port", type=int, default=P["ground_wifi"])
    p.add_argument("--lora-port", type=int, default=P["ground_lora"])
    p.add_argument("--air-wifi-port", type=int, default=P["air_wifi"])
    p.add_argument("--air-lora-port", type=int, default=P["air_lora"])
    p.add_argument("--gcs-ip", default=cfg.LOCALHOST, help="where the GCS app listens (default: %(default)s)")
    p.add_argument("--gcs-port", type=int, default=P["gcs_app"],
                   help="GCS app UDP port; QGroundControl listens on 14550 by default")
    p.add_argument("--gcs-bind-port", type=int, default=P["ground_gcs"],
                   help="local port the GCS app's replies come back to")
    p.add_argument("--dashboard-ip", default=cfg.LOCALHOST)
    p.add_argument("--status-port", type=int, default=P["status"], help="dashboard status port (0 = off)")
    p.add_argument("--control-port", type=int, default=P["ground_control"], help="control port (0 = off)")
    p.add_argument("--probe-sysid", type=int, default=cfg.PROBE_SYSID)
    p.add_argument("--probe-hz", type=float, default=cfg.PROBE_HZ)
    p.add_argument("--dedup-window", type=float, default=cfg.DEDUP_WINDOW_S)
    p.add_argument("--quiet", action="store_true")
    return p.parse_args(argv)


if __name__ == "__main__":
    try:
        GroundNode(parse_args()).run()
    except KeyboardInterrupt:
        print("\nGround node stopped.")
