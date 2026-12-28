"""Bicycle model, PyBullet-uitvoering, afstanden en botsingen."""
import numpy as np
import pybullet as p
import pytest
import config as C
import dynamics
from garage_env import GarageEnv, rect_disc_clearance, wheel_commands


def test_rechtdoor_en_remmen_in_model():
    x = np.array([0.0, 0.0, 0.0, 0.5])
    for _ in range(10):
        x = dynamics.step(x, np.array([0.0, 0.0]))
    assert np.allclose(x, [0.5, 0, 0, 0.5])
    for _ in range(10):
        x = dynamics.step(x, np.array([-9.0, 0.0]))
    assert x[3] == 0.0                                   # stopt en rijdt niet achteruit


def test_inputgrenzen_in_model():
    fast = dynamics.step(np.array([0, 0, 0, 0.0]), np.array([99.0, 0.0]))
    assert fast[3] == pytest.approx(C.A_MAX * C.DT)
    hard = dynamics.step(np.array([0, 0, 0, 0.8]), np.array([0.0, 9.0]))
    assert hard[2] == pytest.approx(0.8 / C.L * np.tan(C.DELTA_MAX) * C.DT)
    assert dynamics.step(np.array([0, 0, 0, C.V_MAX]), np.array([1.0, 0.0]))[3] == C.V_MAX


def test_draaicirkel_model():
    x, xs = np.array([0, 0, 0, 0.8]), []
    for _ in range(2000):
        x = dynamics.step(x, np.array([0, 0.3]), dt=0.005)
        xs.append(x[:2])
    diameter = np.ptp(np.array(xs), axis=0)
    assert np.allclose(diameter / 2, C.L / np.tan(0.3), rtol=0.01)


def test_rollout_is_herhaald_step():
    U = np.random.default_rng(0).normal(size=(3, 5, 2))
    X = dynamics.rollout(np.array([1, 1, 0.3, 0.4]), U)
    x = np.array([1, 1, 0.3, 0.4])
    for t in range(5):
        x = dynamics.step(x, U[1, t])
    assert np.allclose(X[1, -1], x)


def drive(inputs):
    """Rij in PyBullet op een lege vloer; geeft (gemeten, voorspeld) trajecten vanaf stilstand."""
    env = GarageEnv(with_pedestrian=False)
    for body in env.static_ids:
        p.removeBody(body)
    env.static_ids = []
    p.resetBasePositionAndOrientation(env.car, [4, 4, 0.05], [0, 0, 0, 1])
    for _ in range(5):
        env.apply((0, 0), (0, 0))
    real, model = [env.get_state()], [env.get_state()]
    for u in inputs:
        env.apply(u, (0, 0))
        real.append(env.get_state())
        model.append(dynamics.step(model[-1], np.array(u, float)))
    env.close()
    return np.array(real), np.array(model)


def test_pybullet_rechtdoor_en_remmen():
    real, model = drive([(1, 0)] * 10 + [(0, 0)] * 20 + [(-2, 0)] * 10)
    assert np.linalg.norm(real[-1, :2] - model[-1, :2]) < 0.03
    assert np.abs(real[:, 3] - model[:, 3]).max() < 0.05
    assert abs(real[-1, 3]) < 0.02


@pytest.mark.parametrize("delta", [0.2, 0.5, -0.5])
def test_pybullet_draaicirkel(delta):
    real, _ = drive([(1, delta)] * 8 + [(0, delta)] * 40)
    pts = real[15:, :2]
    c = np.linalg.lstsq(np.c_[2 * pts, np.ones(len(pts))], (pts ** 2).sum(1), rcond=None)[0]
    radius = np.sqrt(c[2] + c[0] ** 2 + c[1] ** 2)
    assert radius == pytest.approx(C.L / abs(np.tan(delta)), rel=0.03)


def test_pybullet_fout_over_planhorizon():
    """Over één horizon (2.5 s) met wisselende inputs blijft de modelfout klein."""
    rng = np.random.default_rng(1)
    inputs = [(1, 0)] * 8 + [(rng.uniform(-0.5, 0.5), 0.4 * np.sin(0.4 * i)) for i in range(17)]
    real, model = drive(inputs)
    assert np.linalg.norm(real[:, :2] - model[:, :2], axis=1).max() < 0.08


def test_ackermann_wielen():
    straight = wheel_commands(0.5, 0.0)
    assert straight["left"] == straight["right"] == dict(steer=0.0, rear=0.5, front=0.5)
    left_turn = wheel_commands(0.5, 0.3)
    assert left_turn["left"]["steer"] > 0.3 > left_turn["right"]["steer"]
    assert left_turn["left"]["rear"] < 0.5 < left_turn["right"]["rear"]


def test_rechthoek_schijf_afstand():
    s = np.array([1.0, 2.0, 0.0, 0.0])
    assert rect_disc_clearance(s, (1 + C.CAR_FRONT + 0.5, 2), 0.2) == pytest.approx(0.3)
    assert rect_disc_clearance(s, (1.1, 2 + C.CAR_HALF_WIDTH + 0.2), 0.2) == pytest.approx(0.0)
    assert rect_disc_clearance(s, (1.1, 2.0), 0.2) < 0
    turned = np.array([1.0, 2.0, np.pi / 2, 0.0])
    assert rect_disc_clearance(turned, (1, 2 + C.CAR_FRONT + 0.5), 0.2) == pytest.approx(0.3)


def test_afstand_klopt_met_pybullet_en_omvat_alle_vormen():
    env = GarageEnv()
    state = env.get_state()
    env.clearance_static(state)                          # zet de footprint op de auto
    for q in [(1.3, 1.2), (0.3, 1.5), (1.0, 0.7)]:
        p.resetBasePositionAndOrientation(env.ped, [*q, 0.3], [0, 0, 0, 1])
        near = min(c[8] for c in p.getClosestPoints(env.footprint, env.ped, 3.0))
        assert rect_disc_clearance(state, q, C.PED_RADIUS) == pytest.approx(near, abs=0.005)
    for j in range(p.getNumJoints(env.car)):
        if p.getCollisionShapeData(env.car, j):
            lo, hi = p.getAABB(env.car, j)
            # auto wijst naar +y: x_auto = y_wereld
            assert lo[1] - state[1] >= C.CAR_REAR - 0.003 and hi[1] - state[1] <= C.CAR_FRONT + 0.003
            assert abs(lo[0] - state[0]) <= C.CAR_HALF_WIDTH + 0.003
    env.close()


def test_botsingen_worden_gezien():
    env = GarageEnv()
    env.apply((0, 0), C.PED_START)
    assert not env.hit_pedestrian() and not env.hit_static()
    env.apply((0, 0), C.START[:2] + [0, 0.3])
    assert env.hit_pedestrian()
    for _ in range(60):
        env.apply((1, 0), C.PED_START)
        if env.hit_static():
            break
    assert env.hit_static()
    env.close()
