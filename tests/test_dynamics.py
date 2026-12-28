"""Numerical model invariants and real joint-actuated, headless regression tests."""
import unittest

import numpy as np

import config as C
from dynamics import step
from garage_env import GarageEnv
from validate_dynamics import BRAKE_STEP, brake_distance, compare, manoeuvres, turn_radius


class BicycleTests(unittest.TestCase):
    def test_forward_euler_straight(self):
        state = np.array([1., 2., np.pi / 2, 0.3])
        result = step(state, np.array([0.5, 0.0]), dt=0.2)
        np.testing.assert_allclose(result, [1., 2.06, np.pi / 2, 0.4])

    def test_turn_and_wrap(self):
        for sign in (-1, 1):
            yaw = sign * (np.pi - 0.01)
            state = np.array([0., 0., yaw, 0.6])
            result = step(state, np.array([0., sign * 0.3]))
            expected = yaw + sign * 0.6 * C.DT * np.tan(0.3) / C.L - sign * 2 * np.pi
            self.assertAlmostEqual(result[2], expected)

    def test_batch_clipping(self):
        states = np.array([[0., 0., 0., v] for v in (0.4, 0.4, C.V_MAX, 0.)])
        controls = np.array([[100., 100.], [-100., -100.], [1., 0.], [-1., 0.]])
        result = step(states, controls)
        limit = 0.4 * C.DT * np.tan(C.DELTA_MAX) / C.L
        np.testing.assert_allclose(result[:, 2], [limit, -limit, 0., 0.])
        np.testing.assert_allclose(result[:, 3], [0.4 + C.A_MAX * C.DT,
                                                  0.4 + C.A_MIN * C.DT, C.V_MAX, 0.])
        for state, control, batch_result in zip(states, controls, result):
            np.testing.assert_allclose(step(state, control), batch_result)

    def test_one_observation_many_actions(self):
        state = np.array([1.0, 0.5, 0.1, 0.3])
        controls = np.array([[0.5, 0.1], [0.2, -0.5], [-1.0, 0.0]])
        expected = np.stack([step(state, u) for u in controls])
        np.testing.assert_allclose(step(state, controls), expected)

    def test_maximum_braking(self):
        state = np.array([0., 0., 0., C.V_MAX])
        for _ in range(10):
            state = step(state, np.array([C.A_MIN, 0.]))
        # Forward Euler uses the pre-step speeds 0.8, 0.6, 0.4, 0.2 m/s.
        np.testing.assert_allclose(state, [0.2, 0., 0., 0.], atol=1e-12)


class PyBulletTests(unittest.TestCase):
    def test_straight_and_reproducible_fresh_world(self):
        controls = manoeuvres()["straight"]
        model, car = compare(controls)
        np.testing.assert_allclose(car, compare(controls)[1], atol=1e-9, rtol=0)
        self.assertAlmostEqual(car[-1, 3], C.V_MAX, delta=0.03)
        self.assertLess(np.linalg.norm(car[-1, :2] - model[-1, :2]), 0.1)

    def test_right_turn_and_clipping(self):
        controls = manoeuvres()["turn"]
        model, car = compare(controls)
        self.assertLess(car[-1, 2], car[0, 2] - 1.0)
        self.assertAlmostEqual(turn_radius(car), C.L / np.tan(C.DELTA_MAX), delta=0.1)
        self.assertAlmostEqual(car[-1, 2], model[-1, 2], delta=0.15)
        self.assertLess(np.linalg.norm(car[-1, :2] - model[-1, :2]), 0.2)
        np.testing.assert_allclose(car, compare(10 * controls)[1], atol=1e-9, rtol=0)

    def test_braking(self):
        controls = manoeuvres()["brake"]
        model, car = compare(controls)
        self.assertAlmostEqual(car[BRAKE_STEP, 3], C.V_MAX, delta=0.03)
        self.assertLess(abs(car[-1, 3]), 0.02)
        self.assertAlmostEqual(brake_distance(car), brake_distance(model), delta=0.08)
        controls[BRAKE_STEP:, 0] *= 10
        np.testing.assert_allclose(car, compare(controls)[1], atol=1e-9, rtol=0)

    def test_joint_actuation_and_reset(self):
        env = GarageEnv(gui=False, ped_pos=None)
        self.addCleanup(env.close)
        initial = env.get_state()
        np.testing.assert_allclose(initial, [*C.START, 0.0], atol=1e-4)
        self.assertEqual((len(env.wheels), len(env.steering)), (4, 2))
        for _ in range(5):
            env.apply(np.array([100., -0.3]), None)
        self.assertAlmostEqual(env.v_cmd, 5 * C.DT * C.A_MAX)
        for wheel in env.wheels:
            self.assertGreater(env.physics.getJointState(env.car, wheel)[1], 1.0)
        for hinge in env.steering:
            self.assertLess(env.physics.getJointState(env.car, hinge)[0], -0.2)
        env.reset(ped_pos=None)
        self.assertEqual(env.v_cmd, 0.0)
        np.testing.assert_allclose(env.get_state(), initial, atol=1e-9, rtol=0)

    def test_wall_contact_without_pedestrian(self):
        env = GarageEnv(gui=False, ped_pos=None)
        self.addCleanup(env.close)
        self.assertFalse(env.hit_static())
        for _ in range(round(4.0 / C.DT)):
            env.apply([C.A_MAX, 0.], None)
            if env.hit_static():
                break
        self.assertTrue(env.hit_static())
        self.assertFalse(env.hit_pedestrian())
        self.assertIsNone(env.min_clearance)

    def test_chassis_clearance_latched_contact_and_s0_reset(self):
        # Approach the side halfway between the wheels, normal to the chassis.
        center = C.START[:2] + [0., 0.178]
        ped = center + [0.145 + C.PED_RADIUS + 0.12, 0.]
        env = GarageEnv(gui=False, ped_pos=ped)
        self.addCleanup(env.close)
        body_count = env.physics.getNumBodies()
        self.assertAlmostEqual(env.clearance(), 0.12, delta=0.001)
        for i in range(1, 4):
            env.apply([0., 0.], ped - [0.05 * i, 0.])
            self.assertEqual(env.hit_pedestrian(), i == 3)
        env.apply([0., 0.], ped)
        self.assertGreater(env.clearance(), 0.)
        self.assertLessEqual(env.min_clearance, 0.)
        self.assertTrue(env.hit_pedestrian())
        self.assertFalse(env.hit_static())
        env.reset(ped_pos=None)
        self.assertEqual(env.physics.getNumBodies(), body_count - 1)
        self.assertIsNone(env.ped)
        self.assertIsNone(env.clearance())
        self.assertIsNone(env.min_clearance)
        self.assertFalse(env.hit_pedestrian())
