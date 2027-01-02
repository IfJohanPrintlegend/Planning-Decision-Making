"""RRT*, referentiepad, pilaren, voetgangers, predictors en het seed-schema."""
import config as C
import numpy as np
import pytest
from pedestrian import ConstantVelocity, Crowd, Oracle, Pedestrian
from reference_path import ReferencePath, drivable, path_quality, spline
from rrt_star import ObstacleMap, rrt_star, static_distance
from simulate import STEPS
from world import draw_pillars, generators, make_world

SEEDS = (1000, 1001, 1005)                       # 1005 wordt enkele keren opnieuw getrokken


@pytest.fixture(scope="module")
def worlds():
    return {(sc, s): make_world(sc, s) for s in SEEDS for sc in ("S1", "S2", "S3")}


def test_rrt_star_bekende_kaart():
    m = ObstacleMap([])
    path = rrt_star(m, C.START[:2], C.GOAL, np.random.default_rng(0))
    again = rrt_star(m, C.START[:2], C.GOAL, np.random.default_rng(0))
    assert np.array_equal(path, again)                                     # zelfde seed, zelfde pad
    assert np.allclose(path[0], C.START[:2]) and np.allclose(path[-1], C.GOAL)
    assert m.free_segments(path[:-1], path[1:], C.RRT_INFLATION).all()
    fine = ReferencePath(path, 0.01).xy                                    # los van het raster nagerekend
    assert static_distance(fine, []).min() > C.RRT_INFLATION - 0.02
    assert not np.array_equal(path[:5], rrt_star(m, C.START[:2], C.GOAL, np.random.default_rng(1))[:5])


def test_rrt_star_meer_samples_geeft_geen_langer_pad():
    m = ObstacleMap([])
    length = [np.linalg.norm(np.diff(rrt_star(m, C.START[:2], C.GOAL, np.random.default_rng(2), n), axis=0), axis=1).sum()
              for n in (1000, 3000)]
    assert length[1] < length[0]


def test_rrt_star_zonder_doorgang_geeft_none():
    blocked = [(0.56, y) for y in (1.6, 1.9)] + [(x, 1.7) for x in (0.2, 1.0, 1.4, 1.8)]
    assert rrt_star(ObstacleMap(blocked), C.START[:2], C.GOAL, np.random.default_rng(0), 400) is None


def test_projectie_op_pad():
    path = ReferencePath([[0, 0], [2, 0]])
    s, e = path.project(np.array([[0.52, 0.1], [1.0, -0.2]]), 0.8)
    assert np.allclose(s, [0.52, 1.0], atol=1e-6) and np.allclose(e, [0.1, -0.2], atol=1e-6)


def test_spline_gaat_door_de_punten():
    P = np.array([[0, 0], [1, 0.5], [2, 0], [3, 1.0]])
    line = spline(P, 0.01)
    assert max(np.linalg.norm(line - q, axis=1).min() for q in P) < 0.01


def test_bochtstraal_van_een_cirkel():
    a = np.linspace(0, np.pi, 100)
    circle = 4 + 0.9 * np.column_stack([np.cos(a), np.sin(a)])
    assert path_quality(ReferencePath(circle, 0.05).xy, ObstacleMap([]))[0] == pytest.approx(0.9, rel=0.05)


def test_pilaren_voldoen_aan_de_regels():
    for seed in range(1000, 1030):
        q = draw_pillars(generators(seed)[0])
        assert len(q) == C.N_PILLARS == 5
        r = C.PILLAR_RADIUS
        assert static_distance(q, []).min() - r >= 0.5                                       # muren
        gaps = [np.linalg.norm(a - b) - 2 * r for i, a in enumerate(q) for b in q[:i]]
        assert min(gaps) >= 0.5
        for point in (C.START[:2], C.GOAL):
            assert np.linalg.norm(q - point, axis=1).min() - r >= C.PILLAR_FREE_START


def test_pad_is_rijdbaar_en_botsingsvrij(worlds):
    for w in worlds.values():
        assert drivable(w.path.xy, w.obstacles)
        assert path_quality(w.path.xy, w.obstacles)[0] >= C.L / np.tan(C.DELTA_MAX)
        assert np.allclose(w.path.xy[0], C.START[:2]) and np.allclose(w.path.xy[-1], C.GOAL)
        assert w.path.tangent[0][1] > 0.95                                     # vertrekt in de kijkrichting
        assert np.allclose(np.diff(w.path.s), C.PATH_DS, atol=0.005)


def test_zelfde_seed_zelfde_wereld_en_scenarios_delen_de_omgeving(worlds):
    for s in SEEDS:
        a, b, again = worlds["S1", s], worlds["S3", s], make_world("S3", s)
        assert np.array_equal(a.pillars, b.pillars) and np.array_equal(a.path.xy, b.path.xy)
        assert a.pedestrians == [] and worlds["S2", s].pedestrians == b.pedestrians == again.pedestrians
        assert np.array_equal(again.path.xy, b.path.xy) and again.redraws == b.redraws
    assert not np.array_equal(worlds["S1", 1000].pillars, worlds["S1", 1001].pillars)


def test_afgekeurde_omgeving_wordt_deterministisch_opnieuw_getrokken(worlds):
    w = worlds["S3", 1005]
    assert w.redraws == sum(w.rejected.values())
    expected = draw_pillars(generators(1005, w.redraws)[0])
    assert np.array_equal(w.pillars, expected)
    direct = draw_pillars(np.random.default_rng(np.random.SeedSequence(1005 + 10000 * w.redraws).spawn(4)[0]))
    assert np.array_equal(w.pillars, direct)


def test_s0_heeft_alleen_muren():
    w = make_world("S0", 0)
    assert len(w.pillars) == 0 and w.pedestrians == []


def test_voetgangers_kruisen_het_pad_op_tijd(worlds):
    for s in SEEDS:
        w = worlds["S2", s]
        assert len(w.pedestrians) == 3
        places = [q.s_cross for q in w.pedestrians]
        assert np.diff(places).min() >= C.PED_SPACING
        for q in w.pedestrians:
            assert 0.2 <= q.speed <= 0.4
            expected = q.s_cross / C.PED_MEET_SPEED + C.PED_MEET_DELAY
            assert abs(q.t_meet - expected) <= C.PED_MEET_SPREAD
            at = q.state(np.array([q.t_meet]), False)[0][0]
            assert np.linalg.norm(w.path.xy - at, axis=1).min() < 0.03                    # op het pad
            i = np.searchsorted(w.path.s, q.s_cross)
            angle = np.degrees(np.arccos(abs(np.dot(w.path.tangent[min(i, len(w.path.s) - 1)], q.direction))))
            assert angle >= 50 - 3
            assert q.t_meet - q.t_start >= min(C.PED_LEAD, q.t_meet) - 1e-6 and q.t_start >= -1e-9
            line = q.state(np.linspace(q.t_start, q.t_meet + q.after / q.speed, 200), False)[0]
            assert static_distance(line[np.isfinite(line[:, 0])], w.pillars).min() > C.PED_RADIUS


WALKER = Pedestrian(s_cross=5.0, cross=(4.0, 4.0), direction=(1.0, 0.0), speed=0.3, before=1.5, after=1.2,
                    t_meet=8.0, t_switch=5.0)          # vertrekt op t = 3


def test_verdubbelen():
    t = np.array([2.9, 3.0, 4.9, 5.0, 6.0, 7.9])
    pos, vel = WALKER.state(t, True)
    assert np.isnan(pos[0]).all()
    assert np.allclose(vel[1:, 0], [0.3, 0.3, 0.6, 0.6, 0.6])
    assert np.allclose(pos[1:, 0], [2.5, 3.07, 3.1, 3.7, 4.84])
    same, _ = WALKER.state(t, False)
    assert np.allclose(same[1:4], pos[1:4])                                  # gelijk tot t_switch
    assert np.allclose(WALKER.state(np.array([8.0]), False)[0], [[4.0, 4.0]])
    assert np.isnan(WALKER.state(np.array([12.1]), False)[0]).all()          # weg aan het eind


def test_verdubbelmoment_ligt_tijdens_de_oversteek(worlds):
    for s in SEEDS:
        for q in worlds["S3", s].pedestrians:
            assert q.t_start - 1e-9 <= q.t_switch <= q.t_meet


def test_cv_is_perfect_in_s2_en_kent_t_switch_niet():
    N, k = 30, 40                                                             # t = 4 s, voor t_switch
    s2, s3 = Crowd([WALKER], False, STEPS + N), Crowd([WALKER], True, STEPS + N)
    cv, oracle = ConstantVelocity(), Oracle()
    assert np.allclose(cv.predict(s2, k, N), oracle.predict(s2, k, N))
    assert np.allclose(cv.predict(s3, k, N), cv.predict(s2, k, N))            # ziet het niet aankomen
    truth = WALKER.state((k + 1 + np.arange(N)) * C.DT, True)[0]
    assert np.allclose(oracle.predict(s3, k, N)[0], truth)
    assert not np.allclose(cv.predict(s3, k, N), oracle.predict(s3, k, N))
    after = 55                                                                # na t_switch klopt CV weer
    assert np.allclose(cv.predict(s3, after, 10), oracle.predict(s3, after, 10))
