#!/usr/bin/env python3
"""Unit tests for the fleet bench's setup planning (tools/harness/fleet_bench.py, TASK-3080).

Transit levels and the descent order onto close start points. No simulator, no SITL;
pymavlink is stubbed when it is not installed. Run: python3 tests/fleet_bench_setup_test.py
"""
from __future__ import annotations

import math
import os
import sys
import types
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools",
                                "harness"))
try:
    import pymavlink.mavutil  # noqa: F401
except ImportError:  # planning code only; nothing here talks MAVLink
    _pkg = types.ModuleType("pymavlink")
    _pkg.mavutil = types.ModuleType("pymavlink.mavutil")
    sys.modules["pymavlink"], sys.modules["pymavlink.mavutil"] = _pkg, _pkg.mavutil
import fleet_bench as fb  # noqa: E402


def plans_for(sc: str) -> list:
    return fb.expand(fb.load_scenario(sc))


class TransitLevels(unittest.TestCase):
    def test_every_level_above_every_start(self):
        for sc in ("dense-8", "dense-24", "dense-max", "head-on", "same-pad"):
            plans = plans_for(sc)
            top_start = max(p.route[0][2] for p in plans)
            alts = fb.transit_altitudes(plans)
            self.assertGreaterEqual(min(alts), top_start + fb.TRANSIT_CLEAR_M, sc)
            self.assertGreaterEqual(min(alts), fb.TRANSIT_BASE_M, sc)
            self.assertEqual(len(set(alts)), len(alts), sc)  # one level per drone

    def test_levels_rise_with_start_altitude(self):
        plans = plans_for("dense-max")
        alts = fb.transit_altitudes(plans)
        for i, p in enumerate(plans):
            for j, q in enumerate(plans):
                if p.route[0][2] < q.route[0][2]:
                    self.assertLess(alts[i], alts[j])

    def test_low_scenarios_keep_the_building_level(self):
        self.assertEqual(min(fb.transit_altitudes(plans_for("head-on"))), fb.TRANSIT_BASE_M)


class DescentOrder(unittest.TestCase):
    def test_close_starts_descend_lowest_first(self):
        # PR-Agent's case: dense-max OBS01 (109.7 m) starts 6.1 m from OBS21 (100.6 m).
        plans = plans_for("dense-max")
        waits = fb.descent_waits(plans)
        names = [p.name for p in plans]
        alts = fb.transit_altitudes(plans)
        pairs = 0
        for i, p in enumerate(plans):
            for j, q in enumerate(plans):
                if i == j:
                    continue
                d = math.hypot(p.route[0][0] - q.route[0][0], p.route[0][1] - q.route[0][1])
                if d < fb.DESCENT_NEAR_M and alts[j] < alts[i]:
                    pairs += 1
                    self.assertIn(names[j], waits[i])  # higher level waits for the lower
                    self.assertNotIn(names[i], waits[j])  # never both ways (no deadlock)
        self.assertGreater(pairs, 0)
        self.assertIn("OBS21", waits[1])
        self.assertNotIn("OBS01", waits[21])

    def test_far_starts_do_not_wait(self):
        self.assertEqual(fb.descent_waits(plans_for("head-on")), [[], []])


if __name__ == "__main__":
    unittest.main(verbosity=2)
