"""
Interface Manager -- the AIR side of the dual-link system.

Runs on the companion computer between the flight controller and two radios
(here: two simulated links, see link_wifi.py / link_lora.py).

Downlink (vehicle -> ground):
  * Critical messages (HEARTBEAT, COMMAND_ACK, STATUSTEXT, MISSION_ACK) go out
    on BOTH links, always.
  * Everything else goes out on the ACTIVE link only. While LoRa is active,
    non-critical telemetry is capped at --lora-hz per message type so it fits
    in LoRa's ~680 bytes/s.
  * Once a second it also reports which link is active, as a NAMED_VALUE_INT
    "LINK" (0 = Wi-Fi, 1 = LoRa) from the telemetry-radio component, so a GCS
    can display it.

Uplink (ground -> vehicle):
  * The ground node sends GCS traffic on both links; this node drops the
    duplicate copy (deduplicator.py) so each command reaches the FC once.
  * The ground node also sends keepalive probes on each link. Their arrival
    times and sequence numbers give per-link liveness and measured packet loss.

Link selection (LinkSelector below):
  * Leave Wi-Fi when its probes stop (--link-timeout), its RSSI drops below
    --rssi-threshold, or its measured loss exceeds --max-loss.
  * Return to Wi-Fi only after RSSI is --rssi-hysteresis dB better than the
    threshold and loss is below --recover-loss, for --recover-hold seconds.

Run (normally started for you by run_demo.py):
    python interface_manager.py
Feed it a real ArduPilot SITL instead of mock_sitl.py:
    sim_vehicle.py -v ArduCopter --out=udp:127.0.0.1:14600
"""

import argparse
import csv
import os
import select
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from mav import (CRITICAL_DOWNLINK, command_name, is_vehicle_heartbeat, mavlink, mavutil,
                 new_encoder, new_parser, pack, parse, raw_bytes)
import sim_config as cfg
from deduplicator import PacketDeduplicator
from link_lora import LoraLink
from link_wifi import WifiLink
from metrics_monitor import MetricsMonitor
from netutil import ControlChannel, EventLog, StatusChannel, make_udp_socket, recv_all, safe_sendto

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_LOG = REPO_ROOT / "logs" / "link_log.csv"
LINK_NAMES = {"wifi": "Wi-Fi", "lora": "LoRa"}
# After a link drops, it must stay up this long before the event log calls it UP again,
# so a marginal link at the edge of range logs one DOWN instead of a stream of UP/DOWN.
LINK_UP_EVENT_HOLD_S = 5.0


@dataclass
class LinkView:
    """What the selector needs to know about one link right now."""
    age: Optional[float]    # seconds since anything was heard on it (None = never)
    rssi: float             # dBm, as measured by the air-side radio
    loss: Optional[float]   # measured probe loss over the window (None = no data)


class LinkSelector:
    """Decides which link is primary. Pure logic, no I/O, so it's unit-testable."""

    def __init__(self, rssi_threshold=cfg.WIFI_RSSI_THRESHOLD_DBM, hysteresis=cfg.RSSI_HYSTERESIS_DB,
                 timeout=cfg.LINK_TIMEOUT_S, max_loss=cfg.MAX_USABLE_LOSS,
                 recover_loss=cfg.RECOVER_MAX_LOSS, recover_hold=cfg.RECOVER_HOLD_S):
        self.rssi_threshold = rssi_threshold
        self.hysteresis = hysteresis
        self.timeout = timeout
        self.max_loss = max_loss
        self.recover_loss = recover_loss
        self.recover_hold = recover_hold
        self.active = "wifi"
        self.state = "WAITING"
        self.reason = "starting on Wi-Fi (preferred link)"
        self.switches = 0
        self._good_since = None
        self._ever_heard = False
        self._first_alive_t = None

    def alive(self, view):
        return view.age is not None and view.age < self.timeout

    def _wifi_problem(self, wifi):
        if not self.alive(wifi):
            if wifi.age is None:
                return "no Wi-Fi probes received"
            return f"no Wi-Fi probes for {wifi.age:.1f} s"
        if wifi.rssi < self.rssi_threshold:
            return f"Wi-Fi RSSI {wifi.rssi:.1f} dBm below {self.rssi_threshold:.0f} dBm"
        if wifi.loss is not None and wifi.loss > self.max_loss:
            return f"Wi-Fi loss {wifi.loss * 100:.0f}% above {self.max_loss * 100:.0f}%"
        return None

    def _wifi_recovered(self, wifi):
        return (self.alive(wifi)
                and wifi.rssi >= self.rssi_threshold + self.hysteresis
                and (wifi.loss is None or wifi.loss <= self.recover_loss))

    def _switch(self, to, reason):
        self.active = to
        self.reason = reason
        self.switches += 1
        self._good_since = None
        return reason

    def evaluate(self, now, wifi, lora):
        """Update the decision. Returns the reason string if the active link changed."""
        wifi_alive, lora_alive = self.alive(wifi), self.alive(lora)
        if (wifi_alive or lora_alive) and self._first_alive_t is None:
            self._first_alive_t = now
        self._ever_heard = self._ever_heard or wifi_alive or lora_alive
        switched = None

        if self.active == "wifi":
            problem = self._wifi_problem(wifi)
            # At startup the two links' first probes don't arrive in the same instant;
            # give Wi-Fi one timeout period to be heard before calling it missing.
            starting_up = (wifi.age is None and self._first_alive_t is not None
                           and now - self._first_alive_t < self.timeout)
            if problem and lora_alive and not starting_up:
                switched = self._switch("lora", problem)
        else:
            if self._wifi_recovered(wifi):
                if self._good_since is None:
                    self._good_since = now
                if now - self._good_since >= self.recover_hold:
                    switched = self._switch(
                        "wifi", f"Wi-Fi recovered (RSSI {wifi.rssi:.0f} dBm) for {self.recover_hold:.0f} s")
            else:
                self._good_since = None
            if switched is None and not lora_alive and wifi_alive and self._wifi_problem(wifi) is None:
                switched = self._switch("wifi", "LoRa lost, Wi-Fi usable")

        active_alive = wifi_alive if self.active == "wifi" else lora_alive
        if active_alive:
            self.state = "OK"
        elif wifi_alive or lora_alive:
            self.state = "DEGRADED"
        else:
            self.state = "BOTH_DOWN" if self._ever_heard else "WAITING"
        return switched


class AirNode:
    def __init__(self, args):
        self.args = args
        ip = args.bind_ip
        self.fc_sock = make_udp_socket(ip, args.fc_port)
        self.fc_addr = None
        seed = args.seed
        self.links = {
            "wifi": WifiLink((ip, args.wifi_port), (args.ground_ip, args.ground_wifi_port),
                             simulate=True, seed=seed),
            "lora": LoraLink((ip, args.lora_port), (args.ground_ip, args.ground_lora_port),
                             simulate=True, seed=None if seed is None else seed + 1),
        }
        self.metrics = MetricsMonitor(self.links.keys(), args.loss_window)
        self.selector = LinkSelector(args.rssi_threshold, args.rssi_hysteresis, args.link_timeout,
                                     args.max_loss, args.recover_loss, args.recover_hold)
        self.uplink_dedup = PacketDeduplicator(args.dedup_window)
        self.parsers = {"fc": new_parser(), "wifi": new_parser(), "lora": new_parser()}
        self.radio_encoder = new_encoder(args.fc_sysid, cfg.RADIO_COMPID)
        self.status = StatusChannel((args.dashboard_ip, args.status_port)) if args.status_port else None
        self.control = ControlChannel(ip, args.control_port) if args.control_port else None
        self.events = EventLog("air", echo=not args.quiet)
        self.lora_throttle = not args.no_lora_throttle
        self._lora_last_sent = {}
        self.vehicle = {"heard": None, "armed": None, "mode": "UNKNOWN", "battery": None}
        self.stats = {"fc_rx": 0, "downlink_msgs": 0, "lora_throttled": 0,
                      "uplink_forwarded": 0, "uplink_duplicates": 0, "uplink_commands": 0,
                      "uplink_no_fc": 0}
        self.session = os.urandom(4).hex()
        self.started = time.monotonic()
        self.active_since = self.started
        self._prev_state = None
        self._shown_link_state = {key: None for key in self.links}  # what the event log last said
        self._alive_since = {key: None for key in self.links}
        self._csv_file = self._csv = None
        if args.log:
            Path(args.log).parent.mkdir(parents=True, exist_ok=True)
            self._csv_file = open(args.log, "w", newline="")
            self._csv = csv.writer(self._csv_file)
            self._csv.writerow(["time_s", "distance_m", "x_m", "y_m", "active", "state",
                                "wifi_rssi", "wifi_meas_loss", "wifi_age", "wifi_jammed",
                                "lora_rssi", "lora_meas_loss", "lora_age", "lora_jammed"])

    # ---- main loop -----------------------------------------------------------
    def run(self):
        a = self.args
        self.events.add(f"Interface Manager up -- FC on udp {a.bind_ip}:{a.fc_port}, "
                        f"Wi-Fi :{a.wifi_port}->:{a.ground_wifi_port}, "
                        f"LoRa :{a.lora_port}->:{a.ground_lora_port}")
        sockets = {self.fc_sock: "fc", self.links["wifi"].sock: "wifi", self.links["lora"].sock: "lora"}
        if self.control:
            sockets[self.control.sock] = "control"

        period = 1.0 / cfg.STATUS_HZ
        next_tick = time.monotonic()
        next_csv = next_console = next_link_report = next_tick
        try:
            while True:
                timeout = max(0.0, next_tick - time.monotonic())
                readable, _, _ = select.select(list(sockets), [], [], timeout)
                now = time.monotonic()
                for sock in readable:
                    kind = sockets[sock]
                    if kind == "fc":
                        self._on_fc(now)
                    elif kind == "control":
                        for cmd in self.control.poll():
                            self._on_control(cmd)
                    else:
                        self._on_link_rx(kind, now)

                if now >= next_tick:
                    self._tick(now, period)
                    next_tick = now + period
                if now >= next_link_report:
                    self._report_active_link(now)
                    next_link_report = now + 1.0
                if self._csv and now >= next_csv:
                    self._write_csv(now)
                    next_csv = now + 0.5
                if not a.quiet and now >= next_console:
                    print(self._console_line(now), flush=True)
                    next_console = now + 2.0
        finally:
            if self._csv_file:
                self._csv_file.close()

    # ---- flight controller side ----------------------------------------------
    def _on_fc(self, now):
        for data, addr in recv_all(self.fc_sock):
            if self.fc_addr != addr:
                self.events.add(f"Flight controller connected from {addr[0]}:{addr[1]}")
                self.fc_addr = addr
            for msg in parse(self.parsers["fc"], data):
                self.stats["fc_rx"] += 1
                self._observe_vehicle(msg, now)
                self._route_downlink(msg, now)

    def _observe_vehicle(self, msg, now):
        t = msg.get_type()
        if t == "HEARTBEAT" and is_vehicle_heartbeat(msg):
            self.vehicle["heard"] = now
            armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if self.vehicle["armed"] is not None and armed != self.vehicle["armed"]:
                self.events.add("Vehicle ARMED" if armed else "Vehicle DISARMED")
            self.vehicle["armed"] = armed
            self.vehicle["mode"] = mavutil.mode_string_v10(msg)
        elif t == "GLOBAL_POSITION_INT":
            self.metrics.position.update(msg.lat, msg.lon, msg.relative_alt)
        elif t == "SYS_STATUS" and msg.voltage_battery not in (0, 65535):
            self.vehicle["battery"] = round(msg.voltage_battery / 1000.0, 2)

    def _route_downlink(self, msg, now):
        msg_type = msg.get_type()
        data = raw_bytes(msg)
        self.stats["downlink_msgs"] += 1
        if msg_type in CRITICAL_DOWNLINK:
            targets = ("wifi", "lora")
        elif self.selector.active == "wifi":
            targets = ("wifi",)
        else:
            if self.lora_throttle:
                last = self._lora_last_sent.get(msg_type)
                if last is not None and now - last < 1.0 / self.args.lora_hz:
                    self.stats["lora_throttled"] += 1
                    return
                self._lora_last_sent[msg_type] = now
            targets = ("lora",)
        for key in targets:
            self.links[key].send(data, now)

    def _report_active_link(self, now):
        boot_ms = int((now - self.started) * 1000) & 0xFFFFFFFF
        value = 0 if self.selector.active == "wifi" else 1
        buf = pack(self.radio_encoder, self.radio_encoder.named_value_int_encode(boot_ms, b"LINK", value))
        for link in self.links.values():
            link.send(buf, now)

    # ---- radio side -------------------------------------------------------------
    def _on_link_rx(self, key, now):
        link, health = self.links[key], self.metrics.links[key]
        for data in link.receive(now):
            health.heard(now)
            for msg in parse(self.parsers[key], data):
                if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == self.args.probe_sysid:
                    health.probe(msg.get_seq(), now)
                    continue
                raw = raw_bytes(msg)
                if self.uplink_dedup.is_duplicate(raw, now):
                    self.stats["uplink_duplicates"] += 1
                    continue
                if self.fc_addr is None:
                    self.stats["uplink_no_fc"] += 1
                    continue
                safe_sendto(self.fc_sock, raw, self.fc_addr)
                self.stats["uplink_forwarded"] += 1
                if msg.get_type() == "COMMAND_LONG":
                    self.stats["uplink_commands"] += 1
                    self.events.add(f"Uplink {command_name(msg.command)} arrived first via "
                                    f"{link.name}; forwarded to FC once")

    def _on_control(self, cmd):
        action = cmd.get("action")
        if action == "jam" and cmd.get("link") in self.links:
            link = self.links[cmd["link"]]
            link.jammed = bool(cmd.get("value"))
            self.events.add(f"{link.name} {'JAMMED' if link.jammed else 'jamming cleared'} (from dashboard)",
                            level="warn" if link.jammed else "info")
        elif action == "lora_throttle":
            self.lora_throttle = bool(cmd.get("value"))
            self.events.add(f"LoRa telemetry throttle {'ON' if self.lora_throttle else 'OFF'} (from dashboard)")

    # ---- periodic work -------------------------------------------------------------
    def _views(self, now):
        return {key: LinkView(age=self.metrics.links[key].age(now), rssi=link.rssi_dbm,
                              loss=self.metrics.links[key].loss(now))
                for key, link in self.links.items()}

    def _tick(self, now, dt):
        distance = self.metrics.position.distance_m
        for link in self.links.values():
            link.update_channel(distance, dt)
        views = self._views(now)

        for key, view in views.items():
            # Announce DOWN at once, but UP only after the link has been alive for a while,
            # so a marginal link at the edge of range doesn't flood the event log.
            alive = self.selector.alive(view)
            self._alive_since[key] = (self._alive_since[key] or now) if alive else None
            shown, name = self._shown_link_state[key], LINK_NAMES[key]
            if not alive and shown == "up":
                self.events.add(f"{name} link DOWN (no probes for {self.args.link_timeout:.1f} s)",
                                level="warn")
                self._shown_link_state[key] = "down"
            elif alive and (shown is None or (shown == "down" and now - self._alive_since[key] >= LINK_UP_EVENT_HOLD_S)):
                self.events.add(f"{name} link UP (ground probes received)")
                self._shown_link_state[key] = "up"

        reason = self.selector.evaluate(now, views["wifi"], views["lora"])
        if reason:
            self.active_since = now
            self.events.add(f"SWITCHED to {LINK_NAMES[self.selector.active]}: {reason}", level="warn")
        if self.selector.state != self._prev_state:
            if self.selector.state == "BOTH_DOWN":
                self.events.add("BOTH links down -- critical messages still sent on both", level="alert")
            self._prev_state = self.selector.state

        if self.status:
            self.status.send(self._status(now, views))

    def _status(self, now, views):
        pos = self.metrics.position
        links = {}
        for key, link in self.links.items():
            snap = link.snapshot(now)
            view = views[key]
            snap.update({
                "heard_age": None if view.age is None else round(view.age, 2),
                "meas_loss": None if view.loss is None else round(view.loss, 3),
                "alive": self.selector.alive(view),
                "probes": self.metrics.links[key].probes,
            })
            links[key] = snap
        heard = self.vehicle["heard"]
        wifi = self.links["wifi"]
        a = self.args
        return {
            "node": "air", "session": self.session, "t": time.time(),
            "uptime": round(now - self.started, 1),
            "active": self.selector.active, "state": self.selector.state,
            "reason": self.selector.reason, "active_for": round(now - self.active_since, 1),
            "switches": self.selector.switches, "lora_throttle": self.lora_throttle,
            "links": links,
            "vehicle": {
                "connected": heard is not None and now - heard < 3.0,
                "heard_age": None if heard is None else round(now - heard, 1),
                "armed": self.vehicle["armed"], "mode": self.vehicle["mode"],
                "battery": self.vehicle["battery"],
                "lat": pos.lat, "lon": pos.lon, "alt": round(pos.rel_alt_m, 1),
                "x": round(pos.x_m, 1), "y": round(pos.y_m, 1), "distance": round(pos.distance_m, 1),
            },
            "stats": {**self.stats, "uplink_dedup_window": a.dedup_window},
            "config": {
                "rssi_threshold": a.rssi_threshold, "hysteresis": a.rssi_hysteresis,
                "link_timeout": a.link_timeout, "lora_hz": a.lora_hz,
                "wifi_switch_range_m": round(wifi.range_for_rssi(a.rssi_threshold)),
                "wifi_recover_range_m": round(wifi.range_for_rssi(a.rssi_threshold + a.rssi_hysteresis)),
            },
            "events": self.events.recent(25),
        }

    def _write_csv(self, now):
        views = self._views(now)
        pos = self.metrics.position

        def fmt(value, digits=3):
            return "" if value is None else round(value, digits)

        row = [round(now - self.started, 2), round(pos.distance_m, 1), round(pos.x_m, 1), round(pos.y_m, 1),
               self.selector.active, self.selector.state]
        for key in ("wifi", "lora"):
            v = views[key]
            row += [round(v.rssi, 1), fmt(v.loss), fmt(v.age, 2), int(self.links[key].jammed)]
        self._csv.writerow(row)
        self._csv_file.flush()

    def _console_line(self, now):
        views = self._views(now)
        parts = [f"active={LINK_NAMES[self.selector.active]:<5} state={self.selector.state:<9}",
                 f"dist={self.metrics.position.distance_m:5.0f} m"]
        for key, v in views.items():
            loss = "--" if v.loss is None else f"{v.loss * 100:3.0f}%"
            age = "never" if v.age is None else f"{v.age:4.1f}s"
            jam = " JAM" if self.links[key].jammed else ""
            parts.append(f"{LINK_NAMES[key]} {v.rssi:4.0f} dBm loss {loss} heard {age}{jam}")
        parts.append(f"uplink fwd {self.stats['uplink_forwarded']} dup {self.stats['uplink_duplicates']}")
        return "[air] " + " | ".join(parts)


def parse_args(argv=None):
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--port-offset", type=int, default=0,
                     help="shift every default port by this amount (default: %(default)s)")
    known, _ = pre.parse_known_args(argv)
    P = cfg.ports(known.port_offset)

    p = argparse.ArgumentParser(description="Interface Manager (air side of the dual-link system)",
                                parents=[pre])
    p.add_argument("--bind-ip", default=cfg.LOCALHOST, help="IP this node binds to (default: %(default)s)")
    p.add_argument("--ground-ip", default=cfg.LOCALHOST, help="IP of the ground node (default: %(default)s)")
    p.add_argument("--fc-port", type=int, default=P["fc"], help="UDP port the flight controller sends to")
    p.add_argument("--wifi-port", type=int, default=P["air_wifi"])
    p.add_argument("--lora-port", type=int, default=P["air_lora"])
    p.add_argument("--ground-wifi-port", type=int, default=P["ground_wifi"])
    p.add_argument("--ground-lora-port", type=int, default=P["ground_lora"])
    p.add_argument("--dashboard-ip", default=cfg.LOCALHOST)
    p.add_argument("--status-port", type=int, default=P["status"], help="dashboard status port (0 = off)")
    p.add_argument("--control-port", type=int, default=P["air_control"], help="control port (0 = off)")
    p.add_argument("--fc-sysid", type=int, default=cfg.FC_SYSID)
    p.add_argument("--probe-sysid", type=int, default=cfg.PROBE_SYSID)
    p.add_argument("--rssi-threshold", type=float, default=cfg.WIFI_RSSI_THRESHOLD_DBM,
                   help="leave Wi-Fi below this RSSI in dBm (default: %(default)s)")
    p.add_argument("--rssi-hysteresis", type=float, default=cfg.RSSI_HYSTERESIS_DB,
                   help="dB above threshold required to return to Wi-Fi (default: %(default)s)")
    p.add_argument("--link-timeout", type=float, default=cfg.LINK_TIMEOUT_S,
                   help="seconds without probes before a link is down (default: %(default)s)")
    p.add_argument("--max-loss", type=float, default=cfg.MAX_USABLE_LOSS)
    p.add_argument("--recover-loss", type=float, default=cfg.RECOVER_MAX_LOSS)
    p.add_argument("--recover-hold", type=float, default=cfg.RECOVER_HOLD_S)
    p.add_argument("--loss-window", type=float, default=cfg.LOSS_WINDOW_S)
    p.add_argument("--lora-hz", type=float, default=cfg.LORA_TELEMETRY_HZ,
                   help="max rate per non-critical message type while on LoRa (default: %(default)s)")
    p.add_argument("--no-lora-throttle", action="store_true", help="disable the LoRa telemetry cap")
    p.add_argument("--dedup-window", type=float, default=cfg.DEDUP_WINDOW_S)
    p.add_argument("--log", default=str(DEFAULT_LOG), help="CSV log path, '' to disable (default: %(default)s)")
    p.add_argument("--seed", type=int, default=None, help="random seed for the channel model")
    p.add_argument("--quiet", action="store_true", help="only print events, not periodic status")
    return p.parse_args(argv)


if __name__ == "__main__":
    try:
        AirNode(parse_args()).run()
    except KeyboardInterrupt:
        print("\nInterface Manager stopped.")
