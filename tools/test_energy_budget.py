#!/usr/bin/env python3
"""Tests of energy_budget.py: the limits must really be able to fail (SYS-04)."""
from __future__ import annotations

import contextlib
import copy
import io
import unittest
from unittest import mock

import energy_budget as eb


class EnergyBudgetTest(unittest.TestCase):
    def setUp(self):
        self.data, self.params = eb.load()

    def nominal(self, capacity=None, **changes):
        params = copy.deepcopy(self.params)
        if capacity is not None:
            params["batteria"]["capacita_mah"] = capacity
        return eb.compute(eb.nominal_scenario(self.data, **changes), self.data, params)

    def failed(self, result):
        return [label for label, _, _, good in eb.limit_checks(result, self.data) if not good]

    def run_main(self, capacity):
        params = copy.deepcopy(self.params)
        params["batteria"]["capacita_mah"] = capacity
        with mock.patch.object(eb, "load", return_value=(self.data, params)), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            return eb.main(), out.getvalue()

    def test_small_battery_fails_only_the_autonomy(self):
        result = self.nominal(1500)
        self.assertLess(result["months"], 12)
        self.assertEqual(self.failed(result), ["autonomia >= 12 mesi (SYS-04)"])

    def test_exit_code_with_small_battery(self):
        code, text = self.run_main(1500)
        self.assertEqual(code, 1)
        self.assertIn("[FAIL] autonomia >= 12 mesi", text)

    def test_exit_code_with_ample_battery(self):
        self.assertEqual(self.run_main(10000)[0], 0)

    def test_threshold_is_exactly_twelve_months(self):
        per_mah = self.nominal(1000)["months"] / 1000
        self.assertTrue(self.failed(self.nominal(11.99 / per_mah)))
        self.assertFalse(self.failed(self.nominal(12.01 / per_mah)))

    def test_other_limits_can_fail(self):
        result = self.nominal()
        for key, value in (("rest_ua", 81), ("cycle_mas", 91), ("total_mah", 5.6), ("duty", 0.011)):
            self.assertEqual(len(self.failed({**result, key: value})), 1, key)

    def test_resting_anemometer_does_not_change_the_quiescent_current(self):
        self.assertEqual(self.nominal(anemo_stuck=True)["rest_ua"], self.nominal()["rest_ua"])

    def test_quiescent_current_matches_the_schematic(self):
        # hardware/scripts/calcoli.py: 30.0 and 55.8 uA, plus D10 and D14 (0.2 and 4 uA).
        self.assertAlmostEqual(self.nominal()["rest_ua"], 30.0 + 0.2, delta=0.1)
        self.assertAlmostEqual(self.nominal(worst_currents=True)["rest_ua"], 55.8 + 4.0, delta=0.1)

    def test_gateway_off_and_faulty_phase(self):
        base = self.nominal()
        off = self.nominal(ack_full_windows=True)
        # 600 ms instead of 127 ms of reception, still a single transmission.
        self.assertAlmostEqual(off["cycle_mas"] - base["cycle_mas"], (10.3 + 0.18) * (0.6 - 0.127056)
                               + 12 * 38 * 0.001, places=2)  # 12 more reads of the IRQ register
        fault = self.nominal(fault_resets_day=1.0)
        self.assertGreater(fault["total_mah"] - base["total_mah"], 0.3)  # 26 s with the CPU active
        self.assertLess(self.nominal(radio_skipped=True)["cycle_mas"], base["cycle_mas"])

    def test_extra_cases_add_up(self):
        base = self.nominal()["total_mah"]
        cell = self.nominal(self_discharge_pct_month=2.0)["total_mah"] - base
        anemo = self.nominal(anemo_stuck=True)["total_mah"] - base
        both = self.nominal(self_discharge_pct_month=2.0, anemo_stuck=True)["total_mah"] - base
        # D-020: 3.3 V / 46 kohm for 3 s in each of the 144 cycles, nothing during deep sleep.
        self.assertAlmostEqual(anemo, 3.3 / 46 * 3 * 144 / 3600, places=6)
        self.assertAlmostEqual(cell, self.params["batteria"]["capacita_mah"] * 0.02 / eb.DAYS_PER_MONTH, places=6)
        self.assertAlmostEqual(both, cell + anemo, places=6)


if __name__ == "__main__":
    unittest.main()
