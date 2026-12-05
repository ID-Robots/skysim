#!/usr/bin/env python3
"""Unit tests for the fleet bench metrics (tools/harness/fleet_metrics.py, TASK-3080).

Synthetic tracks only — no simulator, no SITL: loss-of-separation pairs and episodes,
minimum separation, crash attribution from skysim's counters, truth-log sampling, alert
lead time and false alarms. Run: python3 tests/fleet_metrics_test.py
"""
from __future__ import annotations

import io
import math
import os
import random
import sys
import unittest
from datetime import datetime, timezone

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools",
                                "harness"))
import fleet_metrics as fm  # noqa: E402

W0 = 1_796_000_000.0  # a wall clock in December 2026 (epoch seconds)


def straight(p0, v, t):
    return (p0[0] + v[0] * t, p0[1] + v[1] * t, p0[2] + v[2] * t)


def feed(tracker, tracks, t0, t1, dt=0.1):
    """tracks: {name: (start (n, e, alt), velocity (n, e, up))} flown straight."""
    steps = int(round((t1 - t0) / dt))
    for k in range(steps + 1):
        t = t0 + k * dt
        tracker.add(t, {n: straight(p, v, t) for n, (p, v) in tracks.items()})
    tracker.finish()
    return tracker


class LossOfSeparation(unittest.TestCase):
    def test_pairs_need_horizontal_and_vertical(self):
        tracks = {
            "A": ((0, -100, 100), (0, 10, 0)),      # east along n=0
            "B": ((5, 100, 100), (0, -10, 0)),      # head-on, 5 m to the side: LoS
            "C": ((0, -100, 120), (0, 10, 0)),      # 20 m above A all the time: not LoS
            "D": ((25, 100, 86), (0, -10, 0)),      # passes B 20 m aside, 14 m below: LoS
        }
        tr = feed(fm.SeparationTracker(), tracks, 0, 20)
        pairs = {(e.a, e.b) for e in tr.episodes}
        # A-B 5 m aside; A-D 25 m aside, 14 m vertical; B-D 20 m aside, 14 m vertical. C rides
        # 20 m above A (0 m horizontally) and B: never LoS.
        self.assertEqual(pairs, {("A", "B"), ("A", "D"), ("B", "D")})
        # min horizontal separation is the A/C stack (0 m), 3D the A-B pass (5 m)
        self.assertAlmostEqual(tr.min_h[0], 0.0, places=6)
        self.assertEqual(tr.min_3d[1], ("A", "B"))
        self.assertAlmostEqual(tr.min_3d[0], 5.0, places=6)

    def test_boundaries_are_strict(self):
        tracks = {"A": ((0, 0, 100), (0, 0, 0)), "B": ((30, 0, 100), (0, 0, 0)),
                  "C": ((0, 10, 115), (0, 0, 0))}
        tr = feed(fm.SeparationTracker(), tracks, 0, 1)
        pairs = {(e.a, e.b) for e in tr.episodes}
        self.assertNotIn(("A", "B"), pairs)  # exactly 30 m horizontally
        self.assertNotIn(("A", "C"), pairs)  # exactly 15 m vertically
        self.assertEqual(pairs, set())

    def test_configurable_zone(self):
        tracks = {"A": ((0, -100, 100), (0, 10, 0)), "B": ((20, 100, 100), (0, -10, 0))}
        self.assertEqual(len(feed(fm.SeparationTracker(), tracks, 0, 20).episodes), 1)
        self.assertEqual(len(feed(fm.SeparationTracker(pz_h_m=15.0), tracks, 0, 20).episodes), 0)
        self.assertEqual(len(feed(fm.SeparationTracker(pz_h_m=50.0, pz_v_m=1.0), {
            "A": ((0, 0, 100), (0, 0, 0)), "B": ((0, 10, 102), (0, 0, 0))}, 0, 1).episodes), 0)

    def test_episodes_and_unique_pairs(self):
        tr = fm.SeparationTracker()
        # B oscillates 10 m / 50 m from A: in, out, in -> 2 episodes, 1 pair.
        for k, d in enumerate([50, 10, 10, 50, 50, 10, 50]):
            tr.add(float(k), {"A": (0.0, 0.0, 100.0), "B": (0.0, float(d), 100.0)})
        tr.finish()
        self.assertEqual([(e.start, e.end) for e in tr.episodes], [(1.0, 2.0), (5.0, 5.0)])
        s = fm.summarize(tr, [], [], [], 0.0, set())
        self.assertEqual(s["los"]["pairs"], 1)
        self.assertEqual(s["los"]["episodes"], 2)

    def test_intended_pairs_counted_apart(self):
        tracks = {"A": ((-10, 0, 40), (0, 8, 0)), "B": ((10, 0, 40), (0, 8, 0)),
                  "C": ((0, 300, 40), (0, -8, 0))}
        tr = feed(fm.SeparationTracker(), tracks, 0, 30)
        s = fm.summarize(tr, [], [], [], 0.0, {fm.pair_key("B", "A")})
        self.assertEqual(s["los"]["pairs"], 3)            # A-B (intended), A-C, B-C
        self.assertEqual(s["los"]["pairs_unintended"], 2)
        self.assertEqual(len(fm.los_events(tr, {("A", "B")})), 2)

    def test_grid_matches_brute_force(self):
        rnd = random.Random(3)
        tr = fm.SeparationTracker(cell_m=40.0)
        brute: set[tuple[str, str]] = set()
        best = math.inf
        for k in range(30):
            pos = {f"V{i:02d}": (rnd.uniform(-300, 300), rnd.uniform(-300, 300),
                                 rnd.choice([90.0, 100.0, 110.0])) for i in range(40)}
            tr.add(float(k), pos)
            names = sorted(pos)
            for i, a in enumerate(names):
                for b in names[i + 1:]:
                    dh = math.hypot(pos[a][0] - pos[b][0], pos[a][1] - pos[b][1])
                    best = min(best, dh)
                    if dh < 30 and abs(pos[a][2] - pos[b][2]) < 15:
                        brute.add((a, b))
        tr.finish()
        self.assertEqual({(e.a, e.b) for e in tr.episodes}, brute)
        self.assertAlmostEqual(tr.min_h[0], best, places=9)

    def test_min_separation_beyond_the_grid(self):
        tr = feed(fm.SeparationTracker(), {"A": ((0, 0, 50), (0, 0, 0)),
                                           "B": ((0, 500, 50), (0, -1, 0))}, 0, 10, dt=0.5)
        self.assertAlmostEqual(tr.min_h[0], 490.0, places=6)  # coarse pass, once a second
        self.assertEqual(tr.episodes, [])


class Crashes(unittest.TestCase):
    def setUp(self):
        # A and B touch at t=10 (head-on at 10 m/s each); C passes A 0.8 m away at t=20 but
        # skysim saw no contact: a near miss.
        tracks = {"A": ((0, -100, 40), (0, 10, 0)), "B": ((0, 100, 40), (0, -10, 0))}
        self.tr = fm.SeparationTracker()
        for k in range(0, 301):
            t = k * 0.1
            pos = {n: straight(p, v, t) for n, (p, v) in tracks.items()}
            pos["C"] = (0.8, -100 + 10 * 20 - 10 * (t - 20), 40) if t >= 15 else (0, 900, 40)
            self.tr.add(t, pos)
        self.tr.finish()

    def test_counter_rises_merge(self):
        polls = [(0.0, {"A": 0}), (9.8, {"A": 0}), (10.1, {"A": 3}), (10.4, {"A": 5}),
                 (20.0, {"A": 5}), (30.0, {"A": 6})]
        self.assertEqual(fm.counter_rises(polls), {"A": [(9.8, 10.4), (20.0, 30.0)]})

    def test_touch_plus_counters_is_a_crash(self):
        mid = fm.counter_rises([(9.5, {"A": 0, "B": 0, "C": 0}), (10.2, {"A": 2, "B": 2, "C": 0}),
                                (25.0, {"A": 2, "B": 2, "C": 0})])
        midair, building, unexplained, wrecks = fm.crash_events(self.tr, mid, {}, 0, 30)
        self.assertEqual([(e.vehicles, round(e.t, 1)) for e in midair], [(("A", "B"), 10.0)])
        self.assertEqual(unexplained, [])  # the A-C near miss (0.8 m) is no crash
        self.assertEqual(building, [])
        self.assertEqual(wrecks, [])

    def test_same_pair_twice_but_not_the_settling(self):
        tr = fm.SeparationTracker()
        for t in (9.9, 10.0, 10.1, 10.9, 11.0, 11.1, 49.9, 50.0, 50.1):
            d = 0.3 if t in (10.0, 11.0, 50.0) else 5.0
            tr.add(t, {"A": (0.0, 0.0, 40.0), "B": (0.0, d, 40.0)})
        tr.finish()
        polls = [(9.5, {"A": 0, "B": 0}), (10.2, {"A": 2, "B": 2}), (11.2, {"A": 3, "B": 3}),
                 (49.0, {"A": 3, "B": 3}), (50.3, {"A": 5, "B": 5})]
        midair, _, unexplained, _ = fm.crash_events(tr, fm.counter_rises(polls), {}, 0, 60)
        # 10 s and 11 s are one impact (one merged rise); 50 s is a second collision
        self.assertEqual([e.t for e in midair], [10.0, 50.0])
        self.assertEqual(unexplained, [])
        s = fm.summarize(tr, midair, [], unexplained, 0.0, set())
        self.assertEqual((s["crashes"]["midair_pairs"], s["crashes"]["midair_events"]), (1, 2))

    def test_counter_without_touch_is_unattributed(self):
        mid = fm.counter_rises([(0.0, {"C": 0}), (5.0, {"C": 1})])
        midair, _, unexplained, _ = fm.crash_events(self.tr, mid, {}, 0, 30)
        self.assertEqual(midair, [])
        self.assertEqual([(e.vehicles, e.t) for e in unexplained], [(("C",), 5.0)])

    def test_building_crash_and_wreck(self):
        mid = fm.counter_rises([(9.5, {"A": 0, "B": 0}), (10.2, {"A": 1, "B": 1})])
        bld = fm.counter_rises([(0.0, {"A": 0, "C": 0}), (14.0, {"A": 0, "C": 2}),
                                (16.0, {"A": 4, "C": 2})])
        midair, building, _, wrecks = fm.crash_events(self.tr, mid, bld, 0, 30)
        self.assertEqual([(e.vehicles, e.t) for e in building], [(("C",), 14.0)])
        self.assertEqual([(e.vehicles, e.t) for e in wrecks], [(("A",), 16.0)])
        s = fm.summarize(self.tr, midair, building, [], 0.0, set(), wrecks)
        self.assertEqual((s["crashes"]["midair_pairs"], s["crashes"]["midair_vehicles"],
                          s["crashes"]["building"]), (1, 2, 1))

    def test_window(self):
        mid = fm.counter_rises([(9.5, {"A": 0, "B": 0}), (10.2, {"A": 1, "B": 1})])
        self.assertEqual(fm.crash_events(self.tr, mid, {}, 12, 30)[0], [])


class TruthLog(unittest.TestCase):
    def test_sampling_window_and_names(self):
        lines = ["t,vehicle,north,east,down\n"]
        for k in range(1, 801):  # 1 s at 800 Hz, two vehicles, one unnamed
            t = k * 0.00125
            for i in range(3):
                lines.append(f"{t:.4f},{i},{i * 10.0:.4f},{t:.4f},{-5.0 - i:.4f}\n")
        got = list(fm.read_truth(io.StringIO("".join(lines)), {0: "A", 1: "B"}, 10.0,
                                 t_from=0.2, t_to=0.8))
        self.assertEqual(len(got), 7)  # 0.2, 0.3, ... 0.8
        self.assertAlmostEqual(got[0][0], 0.2, places=3)
        self.assertAlmostEqual(got[-1][0], 0.8, places=3)
        self.assertEqual(sorted(got[0][1]), ["A", "B"])
        self.assertEqual(got[0][1]["B"], (10.0, got[0][0], 6.0))  # altitude = -down


class Alerts(unittest.TestCase):
    def setUp(self):
        # Sim runs at half real time from wall W0: sim = (wall - W0) / 2.
        self.tm = fm.TimeMap([(W0, 0.0), (W0 + 200.0, 100.0), (W0 + 400.0, 200.0)])
        self.events = [
            fm.Event("los", ("A", "B"), 100.0, 104.0),
            fm.Event("midair", ("A", "B"), 103.0, 103.0),
            fm.Event("los", ("C", "D"), 150.0, 151.0),
            fm.Event("building", ("E",), 170.0, 170.0),
        ]
        self.resolve = {"11": "A", "12": "B", "13": "C", "14": "D", "15": "E", "16": "F"}

    def wall(self, sim_t):
        return W0 + 2 * sim_t

    def records(self):
        return [
            # A-B predicted 15 s before LoS (warning later on the same id: same alert)
            {"ts": self.wall(85.0), "type": "alert", "id": "a1", "kind": "drone",
             "level": "caution", "drone_ids": [11, 12]},
            {"ts": self.wall(95.0), "type": "alert", "id": "a1", "kind": "drone",
             "level": "warning", "drone_ids": [11, 12]},
            {"ts": self.wall(96.0), "type": "resolution", "id": "r1", "alert_id": "a1"},
            # far too early for that LoS and nothing within 40 s after it: a false alarm
            {"ts": self.wall(40.0), "type": "alert", "id": "a0", "kind": "drone",
             "drone_ids": [11, 12]},
            # E's building crash, 8 s ahead (ISO timestamp)
            {"ts": datetime.fromtimestamp(self.wall(162.0), timezone.utc).isoformat(),
             "type": "alert", "id": "b1", "kind": "building",
             "drone_ids": ["15"]},
            # F never comes near anyone: false alarm; G is unknown to the bench
            {"ts": self.wall(120.0) * 1000, "type": "alert", "id": "f1", "kind": "drone",
             "drone_ids": [16, 99]},
            # geofence: no truth for it, counted but not scored
            {"ts": self.wall(130.0), "type": "alert", "id": "g1", "kind": "geofence",
             "drone_ids": [13]},
            # after the run
            {"ts": self.wall(500.0), "type": "alert", "id": "late", "kind": "drone",
             "drone_ids": [13, 14]},
        ]

    def test_lead_time_and_false_alarms(self):
        res = fm.score_alerts(self.records(), self.events, self.tm, self.resolve, 30.0,
                              0.0, 300.0)
        leads = {(e["kind"], tuple(e["vehicles"])): e["lead_s"] for e in res["per_event"]}
        self.assertEqual(leads[("los", ("A", "B"))], 15.0)
        self.assertEqual(leads[("midair", ("A", "B"))], 18.0)
        self.assertIsNone(leads[("los", ("C", "D"))])      # missed
        self.assertEqual(leads[("building", ("E",))], 8.0)
        self.assertEqual((res["predicted"], res["missed"], res["predicted_ge_10s"]), (3, 1, 2))
        self.assertEqual(res["lead_min_s"], 8.0)
        self.assertEqual(sorted(f["id"] for f in res["false_alarm_list"]), ["a0", "f1"])
        self.assertEqual((res["alerts"], res["true_alerts"], res["false_alarms"]), (5, 2, 2))
        self.assertEqual(res["alerts_unscored_kind"], 1)
        self.assertEqual(res["alerts_outside_window"], 1)
        self.assertEqual(res["resolution_records"], 1)
        self.assertEqual(res["unmatched_drone_ids"], ["99"])

    def test_alert_after_the_event_is_not_a_prediction(self):
        recs = [{"ts": self.wall(101.0), "type": "alert", "id": "x", "kind": "drone",
                 "drone_ids": [11, 12]}]
        res = fm.score_alerts(recs, self.events[:1], self.tm, self.resolve, 30.0, 0.0, 300.0)
        self.assertEqual(res["missed"], 1)
        self.assertEqual(res["false_alarms"], 0)  # LoS still on at 101 s: a true (late) alert

    def test_lookahead_sets_the_window(self):
        recs = [{"ts": self.wall(55.0), "type": "alert", "id": "x", "kind": "drone",
                 "drone_ids": [11, 12]}]
        short = fm.score_alerts(recs, self.events[:1], self.tm, self.resolve, 30.0, 0.0, 300.0)
        long = fm.score_alerts(recs, self.events[:1], self.tm, self.resolve, 40.0, 0.0, 300.0)
        self.assertEqual((short["predicted"], short["false_alarms"]), (0, 1))
        self.assertEqual((long["predicted"], long["false_alarms"]), (1, 0))
        self.assertEqual(long["per_event"][0]["lead_s"], 45.0)

    def test_alert_before_go_predicts_an_event_at_go(self):
        # A-B LoS from 100 s; the run's window starts at 95 s: the 85 s alert still predicts it
        recs = [{"ts": self.wall(85.0), "type": "alert", "id": "pre", "kind": "drone",
                 "drone_ids": [11, 12]},
                {"ts": self.wall(20.0), "type": "alert", "id": "setup", "kind": "drone",
                 "drone_ids": [13, 14]}]
        res = fm.score_alerts(recs, self.events[:1], self.tm, self.resolve, 30.0, 95.0, 300.0)
        self.assertEqual(res["per_event"][0]["lead_s"], 15.0)
        self.assertEqual((res["predicted"], res["missed"]), (1, 0))
        self.assertEqual((res["alerts"], res["false_alarms"], res["alerts_outside_window"]),
                         (0, 0, 2))

    def test_pair_events_need_both_drones_named(self):
        recs = [{"ts": self.wall(90.0), "type": "alert", "id": "solo", "kind": "drone",
                 "drone_ids": [11]},
                {"ts": "not a time", "type": "alert", "id": "bad", "kind": "drone",
                 "drone_ids": [11, 12]}]
        res = fm.score_alerts(recs, self.events[:2], self.tm, self.resolve, 30.0, 0.0, 300.0)
        self.assertEqual((res["predicted"], res["missed"]), (0, 2))
        self.assertEqual((res["alerts"], res["false_alarms"], res["bad_records"]), (1, 1, 1))

    def test_time_parsing(self):
        self.assertEqual(fm.parse_ts(1700000000), 1700000000.0)
        self.assertEqual(fm.parse_ts(1700000000500), 1700000000.5)
        self.assertEqual(fm.parse_ts("1700000000.25"), 1700000000.25)
        self.assertAlmostEqual(fm.parse_ts("2026-12-04T00:00:00.123456789Z"),
                               fm.parse_ts("2026-12-04T00:00:00Z") + 0.123456, places=6)
        self.assertEqual(fm.parse_ts("2026-12-04T00:00:00Z"), fm.parse_ts("2026-12-04T02:00:00+02:00"))
        self.assertEqual(fm.parse_ts("2026-12-04T00:00:00"), fm.parse_ts("2026-12-04T00:00:00Z"))
        self.assertAlmostEqual(self.tm.sim(W0 + 100.0), 50.0)
        self.assertAlmostEqual(self.tm.sim(W0 + 500.0), 250.0)  # extrapolated
        self.assertAlmostEqual(self.tm.sim(W0 - 100.0), -50.0)
        self.assertAlmostEqual(fm.TimeMap([(10.0, 3.0)]).sim(12.0), 5.0)


class Report(unittest.TestCase):
    def test_markdown_rows(self):
        tr = feed(fm.SeparationTracker(), {"A": ((0, -100, 40), (0, 10, 0)),
                                           "B": ((0, 100, 40), (0, -10, 0))}, 0, 20)
        ok = fm.summarize(tr, [], [], [], 0.0, set())
        ok.update(scenario="head-on", drones=2, status="ok",
                  missions={"finished": 2, "total": 2})
        bad = {"scenario": "dense-max", "drones": 60, "status": "failed", "reason": "stalled",
               "bluesky_reference": {"los_pairs": 87, "min_h_sep_m": 0.7}}
        md = fm.markdown_table([ok, bad])
        self.assertIn("| head-on | 2 | yes | 0 / 0 | 0 | 1 (1) | 0.00 m | 0.00 m | 2/2 | – |", md)
        self.assertIn("| dense-max | 60 | **no**: stalled |", md)
        self.assertIn("87 / 0.7 m", md)


if __name__ == "__main__":
    unittest.main(verbosity=1)
