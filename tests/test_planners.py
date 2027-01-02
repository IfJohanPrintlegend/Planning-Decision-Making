"""Kostenfunctie, MPPI-update en DWA. Elke term wordt los nagerekend."""
import config as C
import numpy as np
import pytest
from costs import TrajectoryCost
from dwa import DWA
from dynamics import rollout, step
from mppi import MPPI, importance_weights
from reference_path import ReferencePath, covering_circles
from rrt_star import ObstacleMap

EMPTY = ObstacleMap([])
PATH = ReferencePath([[2.0, 4.4], [7.5, 4.4]])          # recht stuk in het middengebied
S0, X0 = 2.0, np.array([4.0, 4.4, 0.0, 0.0])            # op het pad, kijkt naar +x


def still(xy, theta=0.0, N=2):
    return np.tile(np.array([*xy, theta, 0.0]), (1, N + 1, 1))


def test_cirkels_bedekken_de_rechthoek():
    offsets, r = covering_circles()
    gx, gy = np.meshgrid(np.linspace(C.CAR_REAR, C.CAR_FRONT, 60), np.linspace(-1, 1, 30) * C.CAR_HALF_WIDTH)
    d = np.min([np.hypot(gx - o, gy) for o in offsets], axis=0)
    assert d.max() <= r + 1e-9


def test_vooruitgang_en_dwarsafwijking():
    cost = TrajectoryCost(EMPTY)
    X = np.array([[[4.0, 4.4, 0, 0], [4.05, 4.5, 0, 0], [4.12, 4.4, 0, 0]]])
    assert cost(X, PATH, S0)[0] == pytest.approx(-C.W_PROGRESS * 0.12 + C.W_LATERAL * 0.1 ** 2, abs=1e-4)


@pytest.mark.parametrize("gap", [0.6, 0.1, -0.05])
def test_veiligheidsmarge_en_botsing_met_voetganger(gap):
    cost = TrajectoryCost(EMPTY, d_safe=0.3)
    offsets, r = covering_circles()
    q = X0[:2] + [offsets[-1] + r + C.PED_RADIUS + gap, 0]
    expected = 2 * (C.W_PED * max(0, 0.3 - gap) ** 2 + C.C_COLL * (gap < 0))            # 2 stappen
    one = np.tile(q, (1, 2, 1))
    assert cost(still(X0[:2]), PATH, S0, one)[0] == pytest.approx(expected, abs=1e-3)
    # twee voetgangers tellen op; een afwezige (NaN) telt niet mee
    assert cost(still(X0[:2]), PATH, S0, np.vstack([one, one, one * np.nan]))[0] == pytest.approx(2 * expected, abs=1e-3)


def test_botsing_met_pilaar_en_buiten_de_garage():
    cost = TrajectoryCost(ObstacleMap([(4.2, 4.4)]))
    assert cost(still(X0[:2]), PATH, S0)[0] == pytest.approx(2 * C.C_COLL, abs=1e-3)
    assert TrajectoryCost(EMPTY)(still((8.5, 4.4)), PATH, S0)[0] > C.C_COLL       # min wat vooruitgang


def test_gewichten_tellen_op_tot_een_en_zijn_stabiel():
    w = importance_weights(np.array([1e6, 1e6 + 1.0, 1e9]), 1.0)
    assert np.isfinite(w).all() and w.sum() == pytest.approx(1.0)
    assert w[1] / w[0] == pytest.approx(np.exp(-1))
    assert importance_weights(np.array([0.0, 1.0]), 1e6) == pytest.approx([0.5, 0.5], abs=1e-5)


def test_mppi_update_volgt_vergelijking_12_tot_14():
    """Reken een stap na met de volledige dichtheden p(V) en q(V|U), los van de implementatie."""
    planner = MPPI(EMPTY, seed=3, K=40, N=6, lam=5.0)
    planner.U[:], planner.s = [0.3, 0.1], S0
    nominal = planner.U.copy()
    V = nominal + np.random.default_rng(3).normal(size=(40, 6, 2)) * planner.sigma
    S = planner.cost(rollout(X0, V), PATH, S0)
    log_p = -0.5 * ((V / planner.sigma) ** 2).sum((1, 2))
    log_q = -0.5 * (((V - nominal) / planner.sigma) ** 2).sum((1, 2))
    log_w = -S / planner.lam + log_p - log_q
    w = np.exp(log_w - log_w.max())
    expected = np.clip(np.einsum("k,ktd->td", w / w.sum(), V), [C.A_MIN, -C.DELTA_MAX], [C.A_MAX, C.DELTA_MAX])
    u = planner.plan((X0, None), PATH)
    assert C.ALPHA == 0 and planner.last["weights"].sum() == pytest.approx(1.0)
    assert np.allclose(u, expected[0], atol=1e-6)
    assert np.allclose(planner.U[:-1], expected[1:], atol=1e-6)                  # warm start


def test_mppi_convergeert_op_een_eenvoudig_probleem():
    """Kosten = som (v - 0.5)^2 + theta^2: de auto moet 0.5 m/s rechtuit gaan rijden."""
    planner, x = MPPI(EMPTY, seed=0, K=500, N=10, lam=0.05), np.array([4.0, 4.4, 0.3, 0.0])
    planner.cost = lambda X, *_: (100 * (X[:, 1:, 3] - 0.5) ** 2 + 20 * X[:, 1:, 2] ** 2).sum(1)
    speeds = []
    for _ in range(60):
        x = step(x, planner.plan((x, None), PATH))
        speeds.append(x[3])
    assert np.mean(speeds[30:]) == pytest.approx(0.5, abs=0.05) and abs(x[2]) < 0.06


def test_dwa_kiest_de_goedkoopste_kandidaat():
    planner = DWA(EMPTY)
    planner.s = S0
    U = planner.candidates(0.4)
    x = np.array([*X0[:3], 0.4])
    S = planner.cost(rollout(x, U), PATH, S0)
    assert np.array_equal(planner.plan((x, None), PATH), U[np.argmin(S), 0])
    assert len(U) == C.DWA_N_SPEED * C.DWA_N_STEER
    assert U[..., 0].min() >= C.A_MIN and U[..., 0].max() <= C.A_MAX and np.abs(U[..., 1]).max() <= C.DELTA_MAX


@pytest.mark.parametrize("cls", [MPPI, DWA])
def test_planner_reproduceerbaar_binnen_grenzen_en_rijdt(cls):
    a, b = cls(EMPTY, seed=1), cls(EMPTY, seed=1)
    a.s = b.s = S0
    for _ in range(5):
        ua, ub = a.plan((X0, None), PATH), b.plan((X0, None), PATH)
        assert np.array_equal(ua, ub)
        assert C.A_MIN <= ua[0] <= C.A_MAX and abs(ua[1]) <= C.DELTA_MAX
    assert a.last["plan"][-1, 0] > X0[0] + 0.3                                   # plan gaat vooruit


@pytest.mark.parametrize("cls", [MPPI, DWA])
def test_plan_botst_niet_met_voetganger_op_het_pad(cls):
    planner, x = cls(EMPTY, seed=0), np.array([*X0[:3], C.V_MAX])
    planner.s = S0
    q = np.tile(X0[:2] + [1.3, 0], (1, planner.N, 1))
    for _ in range(6):
        planner.plan((x, q), PATH)
    plan, (offsets, r) = planner.last["plan"], covering_circles()
    gap = min(np.linalg.norm(plan[:, :2] + o * np.c_[np.cos(plan[:, 2]), np.sin(plan[:, 2])] - q[0, 0], axis=1).min()
              for o in offsets) - r - C.PED_RADIUS
    assert gap > 0
