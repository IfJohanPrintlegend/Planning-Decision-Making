"""Randomisatie, voorspelling, afscherming van de toekomst en volledige runs."""
from dataclasses import asdict, replace
import numpy as np
import pytest
import config as C
from dwa import DWA
from mppi import MPPI
from pedestrian import Pedestrian, make_scenario, predict_constant_velocity
from run_experiments import experiments, wilson
from simulate import run


def walk(scenario, steps):
    ped, out = Pedestrian(scenario), []
    for _ in range(steps):
        ped.update()
        out.append((ped.pos, ped.vel))
    return np.array(out)


def test_scenario_is_reproduceerbaar_en_gelijk_tot_t_switch():
    assert make_scenario("S2", 5, 1.0) == make_scenario("S2", 5, 1.0)
    assert make_scenario("S2", 5, 1.0) != make_scenario("S2", 6, 1.0)
    sc = {b: make_scenario(b, 5, 0.5) for b in ("S1", "S2", "S3", "S4", "S5")}
    n = int(sc["S1"].t_switch / C.DT)
    ref = walk(sc["S1"], n)
    for s in sc.values():
        assert {**asdict(s), "behaviour": ""} == {**asdict(sc["S1"]), "behaviour": ""}
        assert np.allclose(walk(s, n), ref)


def test_gedrag_na_t_switch():
    for b, check in {"S1": lambda v, s: np.isclose(v, s.speed), "S2": lambda v, s: v < 1e-9,
                     "S3": lambda v, s: np.isclose(v, s.speed),
                     "S4": lambda v, s: np.isclose(v, C.PED_ACC_FACTOR * s.speed)}.items():
        sc = make_scenario(b, 2, 0.5)
        k = int((sc.t_switch + C.PED_ACC_TIME) / C.DT) + 2
        assert check(np.linalg.norm(walk(sc, k)[-1, 1]), sc), b
    sc = make_scenario("S5", 2, 0.5)
    track = walk(sc, int((sc.t_switch + sc.pause) / C.DT) + 5)
    speed = np.linalg.norm(track[:, 1], axis=1)
    assert speed[int(sc.t_switch / C.DT) + 2] < 1e-9 and speed[-1] == pytest.approx(sc.speed)


def test_constante_snelheid_voorspelling():
    pred = predict_constant_velocity(np.array([1.0, 2.0]), np.array([0.5, 0.0]), 3)
    assert np.allclose(pred, [[1.05, 2], [1.10, 2], [1.15, 2]])


class Spion(DWA):
    """Bewaart alles wat de planner te zien krijgt."""

    def plan(self, observation, path):
        self.seen = getattr(self, "seen", []) + [observation[1].copy()]
        return super().plan(observation, path)


def test_normale_planner_ziet_de_toekomst_niet():
    """S1 en S3 zijn gelijk tot t_switch, dus de voorspelling moet dat ook zijn. De oracle
    ziet het verschil juist wel vooraf."""
    s1 = make_scenario("S1", 3, 0.5)
    k = int(s1.t_switch / C.DT)
    seen = {}
    for oracle in (False, True):
        for sc in (s1, replace(s1, behaviour="S3")):
            spy = Spion()
            run(sc, spy, oracle=oracle)
            seen[oracle, sc.behaviour] = spy.seen
    assert np.allclose(seen[False, "S1"][:k], seen[False, "S3"][:k])
    assert not np.allclose(seen[True, "S1"][k - 1], seen[True, "S3"][k - 1])


@pytest.mark.parametrize("cls", [MPPI, DWA])
def test_run_zonder_voetganger_haalt_doel(cls):
    m, log = run(make_scenario("S0", 0), cls(seed=0))
    assert m["success"] == 1 and m["min_static_clearance"] > 0
    assert m["travel_time"] == pytest.approx(len(log) * C.DT)


def test_run_is_reproduceerbaar():
    a, b = (run(make_scenario("S3", 1), MPPI(seed=4), noise=True)[1] for _ in range(2))
    assert np.array_equal(a, b)


def test_uitkomsten_sluiten_elkaar_uit():
    class Rechtdoor(DWA):
        def plan(self, observation, path):
            super().plan(observation, path)
            return np.array([1.0, 0.0])
    m, _ = run(make_scenario("S0", 0), Rechtdoor())
    assert m["collision_static"] == 1 and m["success"] == 0 and np.isnan(m["travel_time"])


def test_experimenten_zijn_gepaard():
    jobs = experiments(range(4))["E1"]
    per = {(p, z): [j[0] for j in jobs if j[1] == p and j[4] == z] for p in ("mppi", "dwa") for z in (False, True)}
    assert per["mppi", False] == per["dwa", False] and per["mppi", True] == per["dwa", True]


def test_wilson():
    lo, hi = wilson(0, 100)
    assert lo == 0 and 0.03 < hi < 0.04


def test_voetganger_loopt_nergens_door_een_muur():
    from costs import static_distance
    for seed in range(100):
        for b in ("S1", "S3"):
            track = Pedestrian(make_scenario(b, seed, 1.0))._track
            assert static_distance(track).min() >= C.PED_RADIUS - 1e-6
