"""Statistiek tegen bekende waarden, en de indeling van botsingen."""
import numpy as np
import pytest
from analyze import collision_cause, representative_seed
from statistics_tools import bootstrap_median, mcnemar_exact, wilson


def test_wilson_bekende_waarden():
    assert wilson(50, 100) == pytest.approx((0.4038, 0.5962), abs=1e-4)
    assert wilson(0, 10) == pytest.approx((0.0, 0.2775), abs=1e-4)
    assert wilson(10, 10) == pytest.approx((0.7225, 1.0), abs=1e-4)
    assert np.isnan(wilson(0, 0)).all()


def test_mcnemar_bekende_waarden():
    assert mcnemar_exact(0, 5) == pytest.approx(0.0625)            # 2 * (1/2)^5
    assert mcnemar_exact(2, 8) == pytest.approx(2 * (1 + 10 + 45) / 1024)
    assert mcnemar_exact(8, 2) == mcnemar_exact(2, 8)
    assert mcnemar_exact(0, 0) == mcnemar_exact(4, 4) == 1.0


def test_bootstrap():
    m, lo, hi = bootstrap_median([1.0, 1.0, 1.0, np.nan])
    assert (m, lo, hi) == (1.0, 1.0, 1.0)
    d = np.random.default_rng(0).normal(0.5, 1, 400)
    m, lo, hi = bootstrap_median(d)
    assert lo < m < hi and hi - lo == pytest.approx(2 * 1.96 * 1.2533 / 20, rel=0.3)
    assert np.isnan(bootstrap_median([])).all()


def test_oorzaak_van_botsing():
    assert collision_cause({}, dict(collision_ped=0)) == "prediction"
    assert collision_cause({}, dict(collision_ped=1)) == "planner or scenario"


def test_representatieve_seed_is_de_mediaan():
    rows = [dict(scenario="S3", planner="mppi_cv", success=s, travel_time=t, seed=i)
            for i, (s, t) in enumerate([(1, 20.0), (1, 24.0), (0, np.nan), (1, 22.0)])]
    assert representative_seed(rows) == 3
