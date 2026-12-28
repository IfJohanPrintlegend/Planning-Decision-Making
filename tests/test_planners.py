"""Pad, kostenfunctie, MPPI, DWA."""
import numpy as np
import pytest
import config as C
from costs import TrajectoryCost, covering_circles, static_distance
from dwa import DWA
from dynamics import rollout
from mppi import MPPI, importance_weights
from reference_path import ReferencePath

PATH = ReferencePath()


def test_projectie():
    i = 100
    n = np.array([-PATH.tangent[i, 1], PATH.tangent[i, 0]])
    s, e = PATH.project(PATH.xy[i] + 0.1 * n, PATH.s[i])
    assert s == pytest.approx(PATH.s[i], abs=0.03) and e == pytest.approx(0.1, abs=0.01)


def test_pad_is_vrij_voor_de_hele_auto():
    offsets, r = covering_circles()
    clear = min(static_distance(PATH.xy + o * PATH.tangent).min() for o in offsets)
    assert clear > r + C.STATIC_MARGIN


def test_cirkels_bedekken_de_rechthoek():
    offsets, r = covering_circles()
    gx, gy = np.meshgrid(np.linspace(C.CAR_REAR, C.CAR_FRONT, 60), np.linspace(-1, 1, 30) * C.CAR_HALF_WIDTH)
    d = np.min([np.hypot(gx - o, gy) for o in offsets], axis=0)
    assert d.max() <= r + 1e-9


def stil(xy, theta=0.0, N=2):
    return np.tile(np.array([*xy, theta, 0.0]), (1, N + 1, 1))


def test_kosten_per_term():
    cost = TrajectoryCost(d_safe=0.3)
    i = int(np.searchsorted(PATH.s, 10.5))
    X, s = stil(PATH.xy[i], np.arctan2(*PATH.tangent[i][::-1])), PATH.s[i]
    base = cost(X, PATH, s)[0]
    assert abs(base) < 1.0                                                      # stil op het pad: ~0
    offsets, r = covering_circles()
    nose = PATH.xy[i] + offsets[-1] * PATH.tangent[i]
    for gap, expected in [(0.5, 0.0), (0.1, 2 * C.W_PED * 0.2 ** 2), (-0.05, 2 * (C.W_PED * 0.35 ** 2 + C.C_COLL))]:
        ped = nose + (r + C.PED_RADIUS + gap) * PATH.tangent[i]
        assert cost(X, PATH, s, np.tile(ped, (2, 1)))[0] - base == pytest.approx(expected, rel=1e-3, abs=1e-3)
    assert cost(stil(C.PILLARS[0]), PATH, 16.0)[0] >= 2 * C.C_COLL               # in een pilaar


def test_vooruitgang_geeft_lagere_kosten():
    cost = TrajectoryCost()
    x0 = np.array([*PATH.xy[200], np.arctan2(*PATH.tangent[200][::-1]), 0.4])
    fast, slow = np.zeros((1, 10, 2)), np.zeros((1, 10, 2))
    fast[..., 0], slow[..., 0] = 0.5, -1.0
    assert cost(rollout(x0, fast), PATH, PATH.s[200])[0] < cost(rollout(x0, slow), PATH, PATH.s[200])[0]


def test_gewichten_zijn_stabiel():
    S = np.array([1e6, 1e6 + 1.0, 1e9])
    w = importance_weights(S, 1.0)
    assert np.isfinite(w).all() and w.sum() == pytest.approx(1.0)
    assert w[1] / w[0] == pytest.approx(np.exp(-1))
    assert importance_weights(np.array([0.0, 1.0]), 1e6) == pytest.approx([0.5, 0.5], abs=1e-5)


def test_mppi_update_is_het_gewogen_gemiddelde():
    """Reken één stap na met dezelfde random getallen, los van de implementatie."""
    planner, x = MPPI(seed=3, K=40, N=6), np.array([*C.START, 0.0])
    planner.U[:] = [0.3, 0.1]
    eps = np.random.default_rng(3).normal(size=(40, 6, 2)) * planner.sigma
    S = planner.cost(rollout(x, planner.U + eps), PATH, planner.s)
    S = S + planner.gamma * np.einsum("td,ktd->k", planner.U / planner.sigma ** 2, eps)
    w = np.exp(-(S - S.min()) / planner.lam)
    expected = planner.U + np.einsum("k,ktd->td", w / w.sum(), eps)
    expected = np.clip(expected, [C.A_MIN, -C.DELTA_MAX], [C.A_MAX, C.DELTA_MAX])
    u = planner.plan((x, None), PATH)
    assert np.allclose(u, expected[0], atol=1e-6)
    assert np.allclose(planner.U[:-1], expected[1:], atol=1e-6)                  # warm start


@pytest.mark.parametrize("cls", [MPPI, DWA])
def test_planner_reproduceerbaar_en_binnen_grenzen(cls):
    x = np.array([*C.START, 0.0])
    a, b = cls(seed=1), cls(seed=1)
    for _ in range(3):
        ua, ub = a.plan((x, None), PATH), b.plan((x, None), PATH)
        assert np.array_equal(ua, ub)
        assert C.A_MIN <= ua[0] <= C.A_MAX and abs(ua[1]) <= C.DELTA_MAX
    assert ua[0] > 0                                                             # trekt op


@pytest.mark.parametrize("cls", [MPPI, DWA])
def test_planner_remt_voor_voetganger_op_het_pad(cls):
    i = int(np.searchsorted(PATH.s, 10.5))
    x = np.array([*PATH.xy[i], np.arctan2(*PATH.tangent[i][::-1]), C.V_MAX])
    planner = cls(seed=0)
    planner.s = PATH.s[i]
    wall = np.tile(PATH.xy[i] + 1.1 * PATH.tangent[i], (planner.N, 1))
    for _ in range(4):
        u = planner.plan((x, wall), PATH)
    plan = planner.last["plan"]
    offsets, r = covering_circles()
    gap = min(np.linalg.norm(plan[:, :2] + o * np.c_[np.cos(plan[:, 2]), np.sin(plan[:, 2])] - wall[0], axis=1).min()
              for o in offsets) - r - C.PED_RADIUS
    assert gap > 0                                                               # plan botst niet
    assert np.isfinite(u).all()
