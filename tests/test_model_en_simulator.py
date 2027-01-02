"""Bicycle model, PyBullet-uitvoering, afstanden en botsingen."""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
import pybullet as p
import pytest
import dynamics
from garage_env import GarageEnv, wheel_commands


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
    env = GarageEnv()
    for body in env.static_ids:
        p.removeBody(body)
    env.static_ids = []
    p.resetBasePositionAndOrientation(env.car, [4, 4, 0.05], [0, 0, 0, 1])
    for _ in range(5):
        env.apply((0, 0))
    real, model = [env.get_state()], [env.get_state()]
    for u in inputs:
        env.apply(u)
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


def stand_still_with_pedestrian(offsets):
    """Auto staat stil (kijkt naar +y); de voetganger loopt langs de gegeven x-afstanden naast het midden."""
    env = GarageEnv(n_peds=1)
    for _ in range(5):
        env.apply((0, 0), [[np.nan] * 2], [[np.nan] * 2])
    x, y = env.get_state()[:2]
    q = [np.array([[x + C.CAR_HALF_WIDTH + C.PED_RADIUS + o, y + (C.CAR_FRONT + C.CAR_REAR) / 2]]) for o in offsets]
    for a, b in zip(q[:-1], q[1:]):
        env.apply((0, 0), a, b)
    env.close()
    return env


def test_afstand_tot_voetganger_klopt():
    env = stand_still_with_pedestrian([0.5, 0.2, 0.2, 0.6])
    assert env.contact is None
    assert env.ped_clearance[0] == pytest.approx(0.2, abs=0.01)      # kleinste over de hele run


def test_botsing_met_carrosserie_wordt_gezien_ook_als_hij_kort_duurt():
    """Het midden van de zijkant ligt tussen de wielen: zonder het carrosserieblok mist PyBullet dit."""
    env = stand_still_with_pedestrian([0.1, -0.02, 0.1])
    assert env.contact["kind"] == "pedestrian" and env.contact["index"] == 0
    assert abs(env.contact["speed"]) < C.V_PASSIVE
    assert env.ped_clearance[0] <= 0


def test_afwezige_voetganger_botst_niet():
    env = GarageEnv(n_peds=1)
    here = env.get_state()[:2][None]
    env.apply((0, 0), here * np.nan, here)
    env.close()
    assert env.contact is None


def test_botsing_met_muur_en_pilaar():
    for pillars, steps in (((), 60), ([(C.START[0], C.START[1] + 1.2)], 30)):
        env = GarageEnv(pillars)
        for _ in range(steps):
            env.apply((1.0, 0.0))
            if env.contact:
                break
        y = env.get_state()[1]
        env.close()
        assert env.contact["kind"] == "static" and env.contact["speed"] > 0.5
        edge = C.START[1] + 1.2 - C.PILLAR_RADIUS if pillars else C.WALLS[1][1] - C.WALL_T / 2
        assert y + C.CAR_FRONT == pytest.approx(edge, abs=0.05)


def test_omtrek_omvat_alle_vormen():
    env = GarageEnv()
    state = env.get_state()
    for j in range(-1, p.getNumJoints(env.car)):
        if p.getCollisionShapeData(env.car, j):
            lo, hi = p.getAABB(env.car, j)
            # auto wijst naar +y: x_auto = y_wereld. PyBullet telt ca. 1 mm marge op bij de AABB.
            assert lo[1] - state[1] >= C.CAR_REAR - 0.005 and hi[1] - state[1] <= C.CAR_FRONT + 0.005
            assert abs(lo[0] - state[0]) <= C.CAR_HALF_WIDTH + 0.005
    env.close()
