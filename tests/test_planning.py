"""Numerical checks of the local objective, trajectory sampling and MPPI update."""
import unittest

import numpy as np

import config as C
from dynamics import limit_controls, rollout, step
from mppi import MPPI, importance_weights
from planning import GRID, LocalPlanner, ReferencePath, clearances


class PlanningTests(unittest.TestCase):
    def test_projection_and_local_interval(self):
        path = ReferencePath([[0, 0], [2, 0], [2, 3]])
        s, error_sq = path.project(np.array([-1., 1., 2.5, 2.]), np.array([0., .5, 2., 4.]))
        np.testing.assert_allclose(s, [0., 1., 4., 5.])
        np.testing.assert_allclose(error_sq, [1., .25, .25, 1.])
        np.testing.assert_allclose(path.project(2., 2., interval=(0., 1.)), [2., 4.])

    def test_three_discs_cover_vehicle_rectangle(self):
        # At either side of the 0.48 x 0.34 m box, the worst longitudinal
        # offsets occur at the ends or midway between consecutive centres.
        self.assertEqual(len(C.CAR_OFFSETS), 3)
        rear, front = -0.06, 0.42
        offsets = np.sort(C.CAR_OFFSETS)
        boundaries = np.r_[rear, (offsets[1:] + offsets[:-1]) / 2, front]
        nearest = np.abs(boundaries[:, None] - offsets).min(axis=1)
        self.assertLessEqual(np.hypot(nearest.max(), 0.17), C.CAR_RADIUS)

    def test_progress_lateral_and_control_costs(self):
        planner = LocalPlanner(2, 0., ReferencePath([[1., 1.], [2., 1.]]))
        planner.previous_steer = 0.1
        states = np.array([[[1.05, 1.1, 0., 0.], [1.12, 1., 0., 0.]]])
        controls = np.array([[[0.5, 0.3], [0., -0.1]]])
        actual = planner.costs(np.array([1., 1., 0., 0.]), controls, states, None)
        expected = (-0.12 * C.W_PROGRESS + 0.1**2 * C.W_LATERAL + 0.5**2 * C.W_ACCEL
                    + (0.3**2 + 0.1**2) * C.W_STEER + (0.2**2 + 0.4**2) * C.W_CHANGE)
        self.assertAlmostEqual(actual[0], expected)

    def test_static_margin_and_collision(self):
        # Parallel to the outer wall, exactly on grid coordinates.
        for x in (0.10, 0.22, 0.50):
            planner = LocalPlanner(1, 0., ReferencePath([[x, 1.], [x, 2.]]))
            state = np.array([x, 1., np.pi / 2, 0.])
            actual = planner.costs(state, np.zeros((1, 1, 2)), state[None, None], None)
            gap = x - GRID / np.sqrt(2) - C.CAR_RADIUS
            expected = C.W_STATIC * max(0., C.STATIC_MARGIN - gap)**2
            self.assertAlmostEqual(actual[0], expected + (C.COLLISION_COST if gap <= 0 else 0))

    def test_goal_stops_cost_accumulation_only_for_arrived_candidate(self):
        state = np.array([*C.GOAL, 0., 0.])
        state[0] -= 0.4
        path = ReferencePath([state[:2], C.GOAL])
        planner = LocalPlanner(2, 0., path)
        states = np.tile(state, (2, 2, 1))
        states[0, 0, 0] += 0.07  # first candidate enters the goal region
        states[:, 1, 0] = C.GARAGE_SIZE  # synthetic post-arrival wall contact
        scores = planner.costs(state, np.zeros((2, 2, 2)), states, None)
        self.assertAlmostEqual(scores[0], -0.4 * C.W_PROGRESS)
        self.assertGreaterEqual(scores[1] - scores[0], C.COLLISION_COST)

    def test_pedestrian_surface_gap_and_collision(self):
        planner = LocalPlanner(1, 0.2, ReferencePath([[1., 1.], [1., 2.]]))
        state = np.array([1., 1., np.pi / 2, 0.])
        for gap in (0.3, 0.1, -0.01):
            y = 1. + max(C.CAR_OFFSETS) + C.CAR_RADIUS + C.PED_RADIUS + gap
            prediction = np.array([[1., y]])
            _, measured = clearances(state[None, None], prediction)
            self.assertAlmostEqual(measured.item(), gap)
            actual = planner.costs(state, np.zeros((1, 1, 2)), state[None, None], prediction)
            expected = C.W_PEDESTRIAN * max(0., planner.margin - gap)**2
            self.assertAlmostEqual(actual[0], expected + (C.COLLISION_COST if gap <= 0 else 0))

    def test_vectorized_rollouts_match_independent_euler_steps(self):
        state = np.array([*C.START, 0.4])
        controls = np.random.default_rng(42).normal(size=(5, 6, 2))
        paths = rollout(state, controls)
        self.assertEqual(paths.shape, (5, 6, 4))
        for sequence, path in zip(controls, paths):
            x = state
            for u, predicted in zip(sequence, path):
                x = step(x, u)
                np.testing.assert_allclose(predicted, x)


class MPPITests(unittest.TestCase):
    def test_stable_normalization_and_ties(self):
        scores = np.array([1e9, 1e9 + 1e5, 1e9])
        weights = importance_weights(scores, 1e-8)
        self.assertTrue(np.isfinite(weights).all())
        np.testing.assert_allclose(weights, [0.5, 0., 0.5])
        for invalid in ({"samples": 0}, {"temperature": 0.}, {"sigma": [1., 0.]},
                        {"horizon": 0}, {"margin": -0.1}):
            with self.assertRaises(ValueError):
                MPPI(**invalid)

    def test_gaussian_importance_ratio_weighted_action_and_shift(self):
        state = np.array([*C.START, 0.3])
        planner = MPPI(seed=7, samples=16, horizon=3, temperature=1.7, sigma=(1., 0.4))
        nominal = np.array([[0.3, -0.1], [0.2, 0.15], [0.1, -0.2]])
        planner.U[:] = nominal
        raw = np.random.default_rng(7).normal(nominal, planner.sigma, size=(16, 3, 2))
        bounded = limit_controls(raw)
        paths = rollout(state, bounded)
        scores = planner.costs(state, bounded, paths, None)
        # Evaluate both full Gaussian densities on the raw samples. Their
        # normalization constants cancel because their covariances match.
        log_p = -0.5 * ((raw / planner.sigma)**2).sum(axis=(1, 2))
        log_q = -0.5 * (((raw - nominal) / planner.sigma)**2).sum(axis=(1, 2))
        log_weights = log_p - log_q - scores / planner.temperature
        weights = np.exp(log_weights - log_weights.max())
        weights /= weights.sum()
        updated = limit_controls(np.average(raw, axis=0, weights=weights))

        action = planner.plan(state)
        np.testing.assert_allclose(planner.weights, weights)
        np.testing.assert_allclose(action, updated[0])
        np.testing.assert_allclose(planner.U[:-1], updated[1:])
        np.testing.assert_allclose(planner.U[-1], 0.)
        np.testing.assert_allclose(planner.trajectory, rollout(state, updated[None])[0])
        self.assertAlmostEqual(planner.previous_steer, action[1])
