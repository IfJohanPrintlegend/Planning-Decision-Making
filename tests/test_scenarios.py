import unittest

import numpy as np

import config as C
from baseline import GridPlanner
from dynamics import rollout
from mppi import MPPI
from pedestrian import Pedestrian, generate_scenario, predict_cv
from planning import ReferencePath, obstacle_distance


class ScenarioTests(unittest.TestCase):
    def test_seed_pairing_and_bounds(self):
        draws = [generate_scenario("S2", seed) for seed in range(10)]
        self.assertEqual(draws, [generate_scenario("S2", seed) for seed in range(10)])
        for attribute in ("speed", "offset", "change_time"):
            self.assertGreater(len({getattr(case, attribute) for case in draws}), 1)
        self.assertIsNone(generate_scenario("S0", 1).speed)
        xy = np.linspace(C.PED_START, C.PED_END, 1000)
        self.assertGreater(obstacle_distance(*xy.T).min(), C.PED_RADIUS)

    def test_changes_hidden_until_observed(self):
        walkers = [Pedestrian(scenario=generate_scenario(name, 3))
                   for name in ("S1", "S2", "S3", "S4")]
        switch = walkers[1].scenario.change_time
        before = [predict_cv(*ped.state_at(switch - C.DT), 10) for ped in walkers]
        for ped, multiplier, forecast in zip(walkers, [1., 0., -1., 2.], before):
            np.testing.assert_array_equal(forecast, before[0])
            ped.update(switch - C.DT)
            np.testing.assert_allclose(ped.pos, forecast[0])
            np.testing.assert_allclose(ped.vel, multiplier * walkers[0].vel)
            self.assertAlmostEqual(np.linalg.norm(ped.state_at(100.)[1]), 0.)
        np.testing.assert_allclose(walkers[2].state_at(100.)[0], C.PED_START)
        np.testing.assert_allclose(walkers[3].state_at(100.)[0], C.PED_END)

    def test_shared_interface_and_grid_minimum(self):
        path = ReferencePath()
        state = np.array([*C.START, 0.4])
        grid = GridPlanner(path=path)
        mppi = MPPI(path=path, horizon=grid.horizon)
        forecast = predict_cv(C.PED_START, np.zeros(2), grid.horizon)
        scores = grid.costs(state, grid.controls, rollout(state, grid.controls), forecast)
        np.testing.assert_array_equal(grid.plan(state, forecast), grid.controls[scores.argmin(), 0])
        for planner in (grid, mppi):
            action = planner.plan(state, forecast)
            self.assertTrue(C.A_MIN <= action[0] <= C.A_MAX)
            self.assertLessEqual(abs(action[1]), C.DELTA_MAX)
            self.assertEqual(planner.trajectory.shape, (grid.horizon, 4))
