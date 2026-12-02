"""
Unit tests for the dual-link building blocks (no network traffic, runs in about a second).

Run from the repo root:
    python -m unittest discover -s tests -v
"""

import csv
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "MAVLink_Sim"))
sys.path.insert(0, str(ROOT))

import analyze_log  # noqa: E402
import sim_config as cfg  # noqa: E402
from dashboard import DashboardState, validate_control  # noqa: E402
from deduplicator import PacketDeduplicator  # noqa: E402
from interface_manager import LinkSelector, LinkView  # noqa: E402
from link_lora import LoraLink  # noqa: E402
from link_wifi import WifiLink  # noqa: E402
from mav import mavlink, new_encoder, new_parser, pack, parse  # noqa: E402
from metrics_monitor import PositionTracker, SequenceLossTracker  # noqa: E402

ANY = ("127.0.0.1", 0)
NOWHERE = ("127.0.0.1", 9)


class DeduplicatorTests(unittest.TestCase):
    def test_second_copy_is_dropped_within_window(self):
        d = PacketDeduplicator(window_s=2.0)
        self.assertFalse(d.is_duplicate(b"packet-1", now=0.0))
        self.assertTrue(d.is_duplicate(b"packet-1", now=0.5))
        self.assertFalse(d.is_duplicate(b"packet-2", now=0.6))
        self.assertEqual((d.unique, d.duplicates), (2, 1))

    def test_same_bytes_after_window_count_as_new(self):
        d = PacketDeduplicator(window_s=2.0)
        d.is_duplicate(b"x", now=0.0)
        self.assertFalse(d.is_duplicate(b"x", now=2.5))

    def test_memory_is_bounded_by_window(self):
        d = PacketDeduplicator(window_s=1.0)
        for i in range(1000):
            d.is_duplicate(str(i).encode(), now=i * 0.01)
        self.assertLessEqual(len(d), 102)


class SequenceLossTests(unittest.TestCase):
    def test_no_loss(self):
        t = SequenceLossTracker(window_s=5.0)
        for i in range(20):
            t.observe(i, now=i * 0.25)
        self.assertEqual(t.loss_rate(now=5.0), 0.0)

    def test_every_other_packet_lost(self):
        t = SequenceLossTracker(window_s=100.0)
        for i in range(0, 40, 2):
            t.observe(i, now=i * 0.25)
        self.assertAlmostEqual(t.loss_rate(now=10.0), 19 / 39, places=3)

    def test_wraparound_at_256(self):
        t = SequenceLossTracker(window_s=100.0)
        for n, seq in enumerate([253, 254, 255, 0, 1, 2]):
            t.observe(seq, now=n * 0.25)
        self.assertEqual(t.loss_rate(now=2.0), 0.0)

    def test_sender_restart_is_not_counted_as_loss(self):
        t = SequenceLossTracker(window_s=100.0)
        for n, seq in enumerate([100, 101, 102, 7, 8]):  # jump of 161 = restart
            t.observe(seq, now=n * 0.25)
        self.assertEqual(t.loss_rate(now=2.0), 0.0)

    def test_no_data_means_unknown(self):
        t = SequenceLossTracker(window_s=5.0)
        self.assertIsNone(t.loss_rate(now=1.0))
        t.observe(1, now=0.0)
        self.assertIsNone(t.loss_rate(now=10.0))


class LinkModelTests(unittest.TestCase):
    def setUp(self):
        self.wifi = WifiLink(ANY, NOWHERE, simulate=True, seed=1)
        self.lora = LoraLink(ANY, NOWHERE, simulate=True, seed=1)

    def tearDown(self):
        self.wifi.close()
        self.lora.close()

    def test_rssi_falls_with_distance_and_range_inverts_it(self):
        self.assertGreater(self.wifi.path_rssi_dbm(10), self.wifi.path_rssi_dbm(100))
        for d in (20.0, 100.0, 300.0):
            self.assertAlmostEqual(self.wifi.range_for_rssi(self.wifi.path_rssi_dbm(d)), d, places=6)

    def test_wifi_switch_range_is_about_100_m(self):
        self.assertAlmostEqual(self.wifi.range_for_rssi(cfg.WIFI_RSSI_THRESHOLD_DBM), 100, delta=1)

    def test_loss_grows_smoothly_as_rssi_drops(self):
        losses = [self.wifi.loss_for_rssi(r) for r in (-50, -70, -76, -82, -95)]
        self.assertEqual(losses, sorted(losses))
        self.assertLess(losses[0], 0.02)
        self.assertAlmostEqual(losses[2], 0.5, delta=0.01)  # the configured midpoint
        self.assertGreater(losses[-1], 0.99)

    def test_lora_outranges_wifi(self):
        at_250m = 250
        self.assertGreater(self.wifi.loss_for_rssi(self.wifi.path_rssi_dbm(at_250m)), 0.5)
        self.assertLess(self.lora.loss_for_rssi(self.lora.path_rssi_dbm(at_250m)), 0.05)

    def test_jamming_drops_everything(self):
        self.wifi.jammed = True
        self.assertEqual(self.wifi.loss_rate, 1.0)
        results = {self.wifi.send(b"x" * 30, now=i) for i in range(20)}
        self.assertEqual(results, {"lost"})

    def test_lora_bandwidth_cap(self):
        # Burst far more than LoRa can carry in one instant: the token bucket refuses the excess.
        self.lora.loss_floor = 0.0
        self.lora.loss_midpoint_dbm = -200  # no channel loss, isolate the bandwidth limit
        now = self.lora._last_refill
        results = [self.lora.send(b"x" * 60, now=now) for _ in range(20)]
        bucket = self.lora.capacity_bps / 8 * 0.5
        self.assertEqual(results.count("sent"), int(bucket // 60))
        self.assertEqual(results.count("bandwidth"), 20 - int(bucket // 60))
        # A second later the bucket has refilled.
        self.assertEqual(self.lora.send(b"x" * 60, now=now + 1.0), "sent")


def view(age=0.1, rssi=-50.0, loss=0.0):
    return LinkView(age=age, rssi=rssi, loss=loss)


class LinkSelectorTests(unittest.TestCase):
    def setUp(self):
        self.sel = LinkSelector()

    def run_for(self, start, seconds, wifi, lora, step=0.25):
        t, switched = start, []
        while t < start + seconds:
            reason = self.sel.evaluate(t, wifi, lora)
            if reason:
                switched.append((round(t, 2), self.sel.active, reason))
            t += step
        return t, switched

    def test_stays_on_good_wifi(self):
        _, switched = self.run_for(0, 10, view(), view())
        self.assertEqual(switched, [])
        self.assertEqual((self.sel.active, self.sel.state), ("wifi", "OK"))

    def test_weak_wifi_rssi_switches_to_lora(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-72), view())
        self.assertEqual(self.sel.active, "lora")
        self.assertIn("RSSI", self.sel.reason)

    def test_high_wifi_loss_switches_to_lora(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-60, loss=0.5), view())
        self.assertEqual(self.sel.active, "lora")
        self.assertIn("loss", self.sel.reason)

    def test_silent_wifi_switches_to_lora(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(age=1.5), view())
        self.assertEqual(self.sel.active, "lora")

    def test_no_switch_when_lora_is_also_down(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-80), view(age=5.0))
        self.assertEqual(self.sel.active, "wifi")

    def test_hysteresis_and_hold_before_returning_to_wifi(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-75), view())
        self.assertEqual(self.sel.active, "lora")
        # Back above the switch threshold but inside the hysteresis band: stay on LoRa.
        self.run_for(2.25, 5, view(rssi=-68), view())
        self.assertEqual(self.sel.active, "lora")
        # Above threshold + hysteresis, but only for 1.5 s: still LoRa.
        self.run_for(7.25, 1.5, view(rssi=-60), view())
        self.assertEqual(self.sel.active, "lora")
        # Held for the full recover time: back to Wi-Fi.
        _, switched = self.run_for(8.75, 2.0, view(rssi=-60), view())
        self.assertEqual(self.sel.active, "wifi")
        self.assertEqual(len(switched), 1)

    def test_lossy_wifi_does_not_count_as_recovered(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-75), view())
        self.run_for(2.25, 10, view(rssi=-55, loss=0.2), view())
        self.assertEqual(self.sel.active, "lora")

    def test_returns_to_wifi_if_lora_dies(self):
        self.run_for(0, 2, view(), view())
        self.sel.evaluate(2.0, view(rssi=-75), view())
        self.sel.evaluate(2.25, view(rssi=-60), view(age=3.0))
        self.assertEqual(self.sel.active, "wifi")

    def test_startup_grace_for_late_first_wifi_probe(self):
        # LoRa's first probe lands a moment before Wi-Fi's: no spurious switch.
        self.sel.evaluate(0.0, view(age=None), view())
        self.sel.evaluate(0.25, view(age=None), view())
        self.assertEqual(self.sel.active, "wifi")
        self.sel.evaluate(0.5, view(), view())
        self.assertEqual(self.sel.switches, 0)

    def test_states(self):
        self.assertEqual(self.sel.state, "WAITING")
        self.sel.evaluate(0.0, view(age=None), view(age=None))
        self.assertEqual(self.sel.state, "WAITING")
        self.run_for(0.25, 2, view(), view())
        self.sel.evaluate(3.0, view(age=2.0), view(age=2.0))
        self.assertEqual(self.sel.state, "BOTH_DOWN")


class MavHelperTests(unittest.TestCase):
    def test_pack_increments_sequence_and_round_trips(self):
        enc = new_encoder(1, 1)
        a = pack(enc, mavlink.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3))
        b = pack(enc, mavlink.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3))
        msgs = parse(new_parser(), a + b)
        self.assertEqual([m.get_seq() for m in msgs], [0, 1])
        self.assertNotEqual(a, b)  # different seq -> the deduplicator keeps both

    def test_parser_survives_garbage(self):
        enc = new_encoder(1, 1)
        good = pack(enc, mavlink.MAVLink_heartbeat_message(2, 3, 0, 0, 4, 3))
        msgs = parse(new_parser(), b"\x00\xff garbage" + good)
        self.assertEqual([m.get_type() for m in msgs], ["HEARTBEAT"])


class PositionTests(unittest.TestCase):
    def test_distance_from_first_fix(self):
        p = PositionTracker()
        p.update(int(18.5204e7), int(73.8567e7), 30000)
        p.update(int(18.5213e7), int(73.8567e7), 30000)  # 0.0009 deg north ~ 100 m
        self.assertAlmostEqual(p.distance_m, 100, delta=1.5)
        self.assertAlmostEqual(p.x_m, 0, delta=0.5)
        self.assertGreater(p.y_m, 0)


class DashboardTests(unittest.TestCase):
    def test_only_whitelisted_controls_pass(self):
        self.assertEqual(validate_control({"target": "air", "action": "jam", "link": "wifi", "value": 1}),
                         ("air", {"action": "jam", "link": "wifi", "value": True}))
        self.assertEqual(validate_control({"target": "ground", "action": "command", "command": "ARM"})[0], "ground")
        for bad in ({"target": "air", "action": "jam", "link": "eth0"},
                    {"target": "ground", "action": "command", "command": "TERMINATE"},
                    {"target": "x"}, {}):
            with self.assertRaises(ValueError):
                validate_control(bad)

    def test_state_merges_events_and_serves_history_incrementally(self):
        s = DashboardState()
        base = {"node": "air", "session": "a", "active": "wifi", "state": "OK",
                "links": {"wifi": {"rssi": -50}, "lora": {"rssi": -60}}, "vehicle": {"x": 1, "y": 2, "distance": 3}}
        s.ingest({**base, "t": 1, "events": [{"id": 1, "t": 1, "text": "one"}]})
        s.ingest({**base, "t": 2, "events": [{"id": 1, "t": 1, "text": "one"}, {"id": 2, "t": 2, "text": "two"}]})
        snap = s.snapshot()
        self.assertEqual([e["text"] for e in snap["events"]], ["one", "two"])
        self.assertEqual(len(snap["history"]), 2)
        self.assertEqual(len(s.snapshot(since=snap["history"][-1]["i"])["history"]), 0)
        self.assertNotIn("events", snap["air"])
        s.ingest({"node": "mallory"})  # unknown nodes are ignored
        self.assertIsNone(s.snapshot()["ground"])


class AnalyzeLogTests(unittest.TestCase):
    def test_summary_counts_switches_and_time(self):
        header = ["time_s", "distance_m", "x_m", "y_m", "active", "state", "wifi_rssi", "wifi_meas_loss",
                  "wifi_age", "wifi_jammed", "lora_rssi", "lora_meas_loss", "lora_age", "lora_jammed"]
        rows = [[0, 0, 0, 0, "wifi", "OK", -40, 0, 0.1, 0, -50, 0, 0.1, 0],
                [10, 100, 0, 100, "wifi", "OK", -70, 0, 0.1, 0, -85, 0, 0.1, 0],
                [11, 105, 0, 105, "lora", "OK", -71, 0.1, 0.1, 0, -86, 0, 0.1, 0],
                [20, 50, 0, 50, "lora", "BOTH_DOWN", -64, "", 2.0, 0, -80, "", 2.0, 0],
                [22, 40, 0, 40, "wifi", "OK", -62, 0, 0.1, 0, -78, 0, 0.1, 0]]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "log.csv"
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(header)
                w.writerows(rows)
            s = analyze_log.summarise(analyze_log.load_log(path))
        self.assertEqual([sw["to"] for sw in s["switches"]], ["lora", "wifi"])
        self.assertEqual(s["switches"][0]["distance"], 105)
        self.assertAlmostEqual(s["time_on"]["wifi"], 11)
        self.assertAlmostEqual(s["time_on"]["lora"], 9)
        self.assertAlmostEqual(s["down_time"], 2)


if __name__ == "__main__":
    unittest.main()
