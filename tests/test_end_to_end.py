"""
End-to-end test: runs the real dashboard, ground node, interface manager and mock
flight controller (on shifted ports, so it can run next to a live demo), plays
the GCS app itself, and checks the behaviour the project claims:

  1. vehicle telemetry reaches the GCS through the dual link,
  2. a command sent on both links is executed by the flight controller exactly once,
  3. jamming Wi-Fi fails over to LoRa within a few seconds and the GCS never
     loses the vehicle (no heartbeat gap reaching the 3 s "lost" threshold),
  4. clearing the jam brings the link back to Wi-Fi.

Takes about 30 seconds. Run from the repo root:
    python -m unittest discover -s tests -v
"""

import json
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "MAVLink_Sim"))
sys.path.insert(0, str(ROOT))

import run_demo  # noqa: E402
import sim_config as cfg  # noqa: E402
from mav import new_parser, parse  # noqa: E402

GCS_LOST_AFTER_S = 3.0  # ground_node.py reports "GCS LOST the vehicle" after this long


def free_port_offset():
    for offset in range(300, 2000, 100):
        if not run_demo.ports_in_use(offset, gcs=True):
            return offset
    raise RuntimeError("no free block of ports found")


class FakeGcs:
    """Binds the GCS app port and records what a ground station would receive."""

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((cfg.LOCALHOST, port))
        self.sock.settimeout(0.2)
        self.parser = new_parser()
        self.heartbeats = []   # arrival times of vehicle HEARTBEATs
        self.statustext = []
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(65535)
            except (socket.timeout, OSError):
                continue
            now = time.monotonic()
            for msg in parse(self.parser, data):
                with self.lock:
                    if msg.get_type() == "HEARTBEAT" and msg.get_srcSystem() == cfg.FC_SYSID:
                        self.heartbeats.append(now)
                    elif msg.get_type() == "STATUSTEXT":
                        text = msg.text if isinstance(msg.text, str) else msg.text.decode(errors="replace")
                        self.statustext.append(text.rstrip("\x00"))

    def max_heartbeat_gap(self, since, until):
        with self.lock:
            times = [t for t in self.heartbeats if since <= t <= until]
        points = [since] + times + [until]
        return max(b - a for a, b in zip(points, points[1:]))

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        self.sock.close()


class EndToEndTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.offset = free_port_offset()
        P = cfg.ports(cls.offset)
        cls.base = f"http://{cfg.LOCALHOST}:{P['dashboard_http']}"
        cls.tmp = tempfile.TemporaryDirectory()
        cls.gcs = FakeGcs(P["gcs_app"])
        specs = run_demo.build_process_specs(
            cls.offset, mock=True, gcs=False, seed=7,
            mock_args=["--max-range", "0", "--start-disarmed"],   # sit at home: both links good
            air_args=["--log", str(Path(cls.tmp.name) / "link_log.csv"), "--quiet"])
        cls.procs, cls.logs = [], {}
        for name, argv in specs:
            log_path = Path(cls.tmp.name) / f"{name}.log"
            cls.logs[name] = log_path
            out = open(log_path, "wb")
            cls.procs.append(subprocess.Popen(argv, cwd=str(ROOT), stdout=out, stderr=subprocess.STDOUT,
                                              env=run_demo.child_env()))
            out.close()
            time.sleep(0.3)

    @classmethod
    def tearDownClass(cls):
        for proc in cls.procs:
            proc.terminate()
        for proc in cls.procs:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
        cls.gcs.close()
        cls.tmp.cleanup()

    # ---- helpers -------------------------------------------------------------
    def logs_tail(self, lines=12):
        out = []
        for name, path in self.logs.items():
            text = path.read_text(errors="replace").splitlines() if path.exists() else []
            out.append(f"--- {name} ---\n" + "\n".join(text[-lines:]))
        return "\n".join(out)

    def state(self):
        with urllib.request.urlopen(self.base + "/api/state", timeout=2) as r:
            return json.load(r)

    def control(self, body):
        req = urllib.request.Request(self.base + "/api/control", data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=2) as r:
            return json.load(r)

    def wait_for(self, predicate, timeout, what):
        deadline = time.monotonic() + timeout
        last_error = None
        while time.monotonic() < deadline:
            try:
                d = self.state()
                if predicate(d):
                    return d
            except (OSError, KeyError, TypeError) as exc:  # nodes not reporting yet
                last_error = exc
            time.sleep(0.2)
        self.fail(f"timed out after {timeout} s waiting for {what} (last error: {last_error})\n"
                  + self.logs_tail())

    # ---- the scenario (numbered: each step builds on the previous one) -------
    def test_1_telemetry_reaches_gcs(self):
        d = self.wait_for(lambda d: d["air"]["vehicle"]["connected"] and d["air"]["state"] == "OK"
                          and d["ground"]["gcs"]["vehicle_hb_age"] is not None, 20,
                          "vehicle connected and both links up")
        self.assertEqual(d["air"]["active"], "wifi")
        time.sleep(2.5)
        with self.gcs.lock:
            self.assertGreaterEqual(len(self.gcs.heartbeats), 2, "GCS app got no vehicle heartbeats")

    def test_2_command_on_both_links_runs_once(self):
        self.assertFalse(self.state()["air"]["vehicle"]["armed"], "mock FC should start disarmed")
        self.assertEqual(self.control({"target": "ground", "action": "command", "command": "ARM"}), {"ok": True})
        d = self.wait_for(lambda d: (d["ground"]["last_ack"] or {}).get("result") == "ACCEPTED"
                          and d["air"]["vehicle"]["armed"], 8, "ARM to be acknowledged")
        self.assertEqual(d["ground"]["last_ack"]["command"], "COMPONENT_ARM_DISARM")
        time.sleep(2.5)  # past the dedup window, so a late second copy would have run by now
        d = self.state()
        self.assertEqual(d["air"]["stats"]["uplink_commands"], 1, "command forwarded to the FC more than once")
        executed = [t for t in self.gcs.statustext if "(cmd #" in t]
        self.assertEqual(len(executed), 1, f"flight controller reports: {executed}")
        self.assertIn("(cmd #1)", executed[0])

    def test_3_jam_wifi_fails_over_without_losing_vehicle(self):
        self.assertEqual(self.state()["air"]["active"], "wifi")
        jam_at = time.monotonic()
        self.assertEqual(self.control({"target": "air", "action": "jam", "link": "wifi", "value": True}),
                         {"ok": True})
        self.wait_for(lambda d: d["air"]["active"] == "lora", 5, "failover to LoRa")
        failover_s = time.monotonic() - jam_at
        self.assertLess(failover_s, 4.0)
        time.sleep(6)  # stay jammed: everything now rides on LoRa
        gap = self.gcs.max_heartbeat_gap(jam_at, time.monotonic())
        self.assertLess(gap, GCS_LOST_AFTER_S, f"GCS went {gap:.1f} s without a vehicle heartbeat")
        events = [e["text"] for e in self.state()["events"]]
        self.assertFalse([e for e in events if "LOST the vehicle" in e], events)

    def test_4_unjam_returns_to_wifi(self):
        self.assertEqual(self.control({"target": "air", "action": "jam", "link": "wifi", "value": False}),
                         {"ok": True})
        # Loss window (5 s) must clear the jammed period, then the 2 s recover hold.
        d = self.wait_for(lambda d: d["air"]["active"] == "wifi", 20, "return to Wi-Fi")
        self.assertEqual(d["air"]["state"], "OK")
        self.assertGreaterEqual(d["air"]["switches"], 2)


if __name__ == "__main__":
    unittest.main()
