"""
Interface Manager: picks Wi-Fi or LoRa as the active link and duplicates
critical MAVLink messages across both.

This is a network-loopback SIMULATION, not a driver for real radios: it
listens for MAVLink on a UDP port (fed by mock_sitl.py), and forwards to two
more UDP ports representing "the Wi-Fi radio" and "the LoRa radio" -- each
with a simulated RSSI/loss model from link_wifi.py / link_lora.py. There is
no SPI/UART/AT-command driver here. See MAVLink_Sim/README.md.

Switching decision: move to LoRa if the simulated Wi-Fi RSSI drops below
--rssi-threshold OR the FC's HEARTBEAT hasn't been seen within
--heartbeat-timeout seconds; move back to Wi-Fi once RSSI recovers past
threshold + --rssi-hysteresis and heartbeats resume. HEARTBEAT is always
duplicated to both links; high-rate GLOBAL_POSITION_INT is sent on the
active link only, to avoid saturating LoRa's much lower bandwidth.

Run (three terminals):
    python mock_sitl.py
    python interface_manager.py
    python deduplicator.py
    python analyze_log.py            # after stopping the daemon, to plot the log

Run with a manual Wi-Fi kill switch for demos (type 'down'/'up' + Enter):
    python interface_manager.py --manual
"""

import argparse
import os
import random
import sys
import threading
import time

from pymavlink import mavutil

from link_wifi import WifiLink
from link_lora import LoraLink
from metrics_monitor import MetricsMonitor

DEFAULT_FC_PORT = 14550
DEFAULT_WIFI_PORT = 14551
DEFAULT_LORA_PORT = 14552
DEFAULT_FORWARD_IP = "127.0.0.1"
DEFAULT_LOG = "im_daemon_log.csv"


class InterfaceManager:
    def __init__(self, wifi: WifiLink, lora: LoraLink, metrics: MetricsMonitor, forward_ip,
                 rssi_threshold, rssi_hysteresis):
        self.wifi = wifi
        self.lora = lora
        self.metrics = metrics
        self.forward_ip = forward_ip
        self.rssi_threshold = rssi_threshold
        self.rssi_hysteresis = rssi_hysteresis
        self.active_link = "Wi-Fi"
        self.last_lat = 0
        self.last_lon = 0

    def update_active_link(self, distance_m):
        rssi, _ = self.wifi.get_metrics(distance_m)
        hb_timeout = self.metrics.heartbeat_timed_out()

        if hb_timeout or rssi < self.rssi_threshold:
            self.active_link = "LoRa"
        elif not hb_timeout and rssi > (self.rssi_threshold + self.rssi_hysteresis):
            self.active_link = "Wi-Fi"
        return rssi

    def links_for(self, msg_type):
        """Which link(s) to forward this message type on."""
        if msg_type == "HEARTBEAT":
            return [self.wifi, self.lora], "DUPLICATE"
        if self.active_link == "Wi-Fi":
            return [self.wifi], "SINGLE_WIFI"
        return [self.lora], "SINGLE_LORA"

    def forward(self, raw_packet, links):
        forwarded = 0
        for link in links:
            distance_m = self.metrics.distance_from_home_m(self.last_lat, self.last_lon) \
                if self.last_lat else 0.0
            _, loss_rate = link.get_metrics(distance_m)
            if random.random() > loss_rate:
                link.send(raw_packet, self.forward_ip)
                forwarded += 1
        return forwarded


def manual_override_thread(wifi: WifiLink):
    print("\n[MANUAL] Type 'down' to force Wi-Fi failure, 'up' to recover.")
    for line in sys.stdin:
        cmd = line.strip().lower()
        if cmd == "down":
            wifi.set_forced_down(True)
            print("[MANUAL] Wi-Fi forced DOWN")
        elif cmd == "up":
            wifi.set_forced_down(False)
            print("[MANUAL] Wi-Fi forced UP")
        elif cmd:
            print(f"[MANUAL] unrecognized '{cmd}', use 'up' or 'down'")


def run(args):
    wifi = WifiLink(args.wifi_port, switch_threshold_rssi=args.rssi_threshold)
    lora = LoraLink(args.lora_port)
    metrics = MetricsMonitor(heartbeat_timeout_s=args.heartbeat_timeout)
    im = InterfaceManager(wifi, lora, metrics, args.forward_ip,
                           args.rssi_threshold, args.rssi_hysteresis)

    if args.manual:
        threading.Thread(target=manual_override_thread, args=(wifi,), daemon=True).start()

    print(f"Interface Manager listening on 0.0.0.0:{args.fc_port} "
          f"(expecting FC system id {args.fc_system_id})")
    print(f"Forwarding Wi-Fi -> {args.forward_ip}:{args.wifi_port}, "
          f"LoRa -> {args.forward_ip}:{args.lora_port}")

    try:
        mav_in = mavutil.mavlink_connection(f"udpin:0.0.0.0:{args.fc_port}", timeout=0.01)
    except Exception as exc:
        print(f"Error establishing MAVLink connection: {exc}")
        return

    if os.path.exists(args.log):
        os.remove(args.log)
    log_file = open(args.log, "w")
    log_file.write("Timestamp,Distance_m,RSSI,ActiveLink,WiFi_Loss,LoRa_Loss,SeqLoss,Mode\n")

    print("\nTime  | Dist  | RSSI  | Active | W Loss | L Loss | SeqLoss | Mode")
    print("--------------------------------------------------------------------")

    start_time = time.time()
    try:
        while True:
            msg = mav_in.recv_msg()

            if msg and msg.get_type() != "BAD_DATA":
                if msg.get_srcSystem() != args.fc_system_id:
                    continue

                try:
                    metrics.on_sequenced_message(msg.get_seq())
                except Exception:
                    pass

                raw_packet = msg.get_msgbuf()
                msg_type = msg.get_type()

                if msg_type == "HEARTBEAT":
                    metrics.on_heartbeat()

                if msg_type == "GLOBAL_POSITION_INT":
                    im.last_lat, im.last_lon = msg.lat, msg.lon

                distance_m = metrics.distance_from_home_m(im.last_lat, im.last_lon) if im.last_lat else 0.0
                rssi = im.update_active_link(distance_m)
                links, mode = im.links_for(msg_type)
                im.forward(raw_packet, links)

                if msg_type in ("HEARTBEAT", "GLOBAL_POSITION_INT"):
                    _, w_loss = wifi.get_metrics(distance_m)
                    _, l_loss = lora.get_metrics(distance_m)
                    seq_loss = metrics.seq_loss.loss_rate()
                    now = time.time()
                    log_file.write(f"{now:.3f},{distance_m:.2f},{rssi:.2f},{im.active_link},"
                                    f"{w_loss:.2f},{l_loss:.2f},{seq_loss:.3f},{mode}\n")
                    log_file.flush()
                    elapsed = now - start_time
                    print(f"{elapsed:5.2f} | {distance_m:5.0f} | {rssi:5.0f} | "
                          f"{im.active_link:<6} | {w_loss:5.2f} | {l_loss:5.2f} | "
                          f"{seq_loss:6.3f}  | {mode:<10}")

            time.sleep(0.001)
    finally:
        log_file.close()
        wifi.close()
        lora.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Interface Manager (simulated Wi-Fi/LoRa switching)")
    parser.add_argument("--fc-port", type=int, default=DEFAULT_FC_PORT)
    parser.add_argument("--wifi-port", type=int, default=DEFAULT_WIFI_PORT)
    parser.add_argument("--lora-port", type=int, default=DEFAULT_LORA_PORT)
    parser.add_argument("--forward-ip", default=DEFAULT_FORWARD_IP,
                         help="destination IP for forwarded packets (default: %(default)s)")
    parser.add_argument("--fc-system-id", type=int, default=1)
    parser.add_argument("--rssi-threshold", type=float, default=-60.0,
                         help="simulated RSSI (dBm) below which Wi-Fi is considered down")
    parser.add_argument("--rssi-hysteresis", type=float, default=5.0,
                         help="dBm above threshold required before switching back to Wi-Fi")
    parser.add_argument("--heartbeat-timeout", type=float, default=3.0)
    parser.add_argument("--manual", action="store_true",
                         help="enable a stdin thread to force Wi-Fi up/down for demos")
    parser.add_argument("--log", default=DEFAULT_LOG)
    return parser.parse_args()


if __name__ == "__main__":
    try:
        run(parse_args())
    except KeyboardInterrupt:
        print("\nInterface Manager stopped by user.")
