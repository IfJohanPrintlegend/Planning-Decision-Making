"""Experimental pairing, outcome accounting and closed-loop PyBullet checks."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

import config as C
from pedestrian import SCENARIOS, Pedestrian, Scenario, generate_scenario
from run_experiments import design, execute, summarize
from simulate import forecast, outcome, run_trial


class ExperimentTests(unittest.TestCase):
    def test_schedule_reuses_defaults_and_excludes_dummy_speeds(self):
        def schedule(name):
            return list(design(name, SCENARIOS, range(20), [0.5, 1.0]))
        self.assertEqual(len(schedule("E1")), 360)
        self.assertEqual(len(schedule("E2")), 180)
        self.assertEqual(len(schedule("E3")), 480)
        self.assertEqual(len(schedule("E4")), 800)
        self.assertEqual(len(schedule("E5")), 320)
        self.assertEqual(len(schedule("all")), 1320)
        pairs = list(design("all", ["S0", "S2"], [4, 4], [0.3, 0.3]))
        self.assertEqual(len(pairs), 10)
        self.assertTrue(all(case is pairs[2][0] for case, _, _ in pairs[2:]))
        self.assertTrue(all(len(options) <= 1 for _, _, options in pairs))

    def test_resume_verifies_recorded_inputs_and_preserves_rows(self):
        trials = list(design("E1", ["S3"], [0], [0.5]))
        with TemporaryDirectory() as folder, patch.object(C, "T_MAX", 0.1):
            output = Path(folder) / "trials.csv"
            execute(trials[:1], output)
            original = output.read_bytes()
            with self.assertRaises(ValueError):
                execute(trials[::-1], output, resume=True)
            execute(trials, output, resume=True)
            self.assertTrue(output.read_bytes().startswith(original))
            with output.open() as stream:
                self.assertEqual([r["series"] for r in csv.DictReader(stream)], ["mppi", "grid"])

    def test_collision_precedes_arrival_and_timeout(self):
        goal = np.r_[C.GOAL, 0., 0.]
        self.assertEqual(outcome(goal, True, False, True), "collision_pedestrian")
        self.assertEqual(outcome(goal, False, True, False), "collision_static")
        self.assertEqual(outcome(goal, False, False, True), "goal")
        self.assertEqual(outcome(C.START, False, False, True), "timeout")
        self.assertIsNone(outcome(C.START, False, False, False))

    def test_cv_does_not_read_future_and_oracle_matches_truth(self):
        case = generate_scenario("S3", 1)
        ped = Pedestrian(scenario=case)
        t = case.change_time - 0.2
        ped.update(t - C.DT)
        with patch.object(ped, "state_at", side_effect=AssertionError("Future leaked")):
            cv = forecast(ped, t, 10)
        future = forecast(ped, t, 10, oracle=True)
        self.assertGreater(np.linalg.norm(cv[-1] - future[-1]), 0.1)
        for i, expected in enumerate(future):
            ped.update(t + i * C.DT)
            np.testing.assert_allclose(ped.pos, expected)

    def test_failure_is_counted_and_threshold_independent_of_margin(self):
        with patch.object(C, "T_MAX", 0.1):
            rows = [dict(series="margin", **run_trial(generate_scenario("S2", 0), margin=m))
                    for m in (0., 2.)]
        for row in rows:
            self.assertEqual(row["outcome"], "timeout")
            self.assertEqual(row["violation"], 0)
            self.assertEqual(row["eval_gap_m"], C.EVAL_GAP)
            self.assertIsNone(row["travel_s"])
        summary = list(summarize(rows))
        self.assertTrue(all(row["timeout_rate"] == 1 for row in summary))
        self.assertTrue(all(row["success_rate"] == 0 for row in summary))


class ClosedLoopTests(unittest.TestCase):
    def test_both_planners_navigate_original_garage(self):
        for planner in ("mppi", "grid"):
            with self.subTest(planner=planner):
                row = run_trial(generate_scenario("S0", 0), planner)
                self.assertEqual(row["outcome"], "goal")
                self.assertIsNone(row["min_clearance_m"])
                self.assertIsNone(row["violation"])
                self.assertEqual(row["elapsed_s"], row["travel_s"])

    def test_stationary_pedestrian_on_first_crossing(self):
        # A controlled fixture outside the randomized design.
        case = Scenario("S1", seed=0, nominal_speed=0., speed=0., offset=2.07)
        row = run_trial(case)
        self.assertEqual(row["outcome"], "goal")
        self.assertGreater(row["min_clearance_m"], 0.)

    def test_constant_and_unexpected_crossing(self):
        for scenario in ("S1", "S3"):
            with self.subTest(scenario=scenario):
                row = run_trial(generate_scenario(scenario, 0))
                self.assertEqual(row["outcome"], "goal")
                self.assertGreater(row["min_clearance_m"], 0.)
                self.assertLess(row["min_clearance_m"], 0.5)
                self.assertEqual(row["success"] + row["collision"] + row["timeout"], 1)
