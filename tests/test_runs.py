"""Metrics, volledige runs en run_all.py (hervatten, fouten, hergebruik)."""
import csv
import json
import os
import config as C
import numpy as np
import pytest
import run_all
import simulate
from pedestrian import Pedestrian
from simulate import classify, collision_details, run
from world import make_world


def test_uitkomst_botsing_gaat_voor_doel():
    goal, start = np.array([*C.GOAL, 0, 0]), np.array([*C.START, 0])
    assert classify(dict(kind="pedestrian"), goal, True) == "collision_pedestrian"
    assert classify(dict(kind="static"), start, False) == "collision_static"
    assert classify(None, goal + [C.GOAL_TOL - 0.01, 0, 0, 0], True) == "goal"
    assert classify(None, goal + [C.GOAL_TOL + 0.01, 0, 0, 0], False) is None
    assert classify(None, start, True) == "timeout"


def test_gegevens_van_een_botsing():
    q = Pedestrian(5.0, (4.0, 4.0), (1.0, 0.0), 0.3, 1.5, 1.2, t_meet=8.0, t_switch=5.0)
    log = dict(state=np.tile([4.0, 4.0, 0, 0], (70, 1)), peds=np.tile([[1.0, 0.0]], (70, 1, 1)))
    d = collision_details(dict(kind="pedestrian", index=0, time=6.5, speed=0.01), [q], True, log)
    assert d["hit_passive"] == 1 and d["hit_doubled"] == 1
    assert d["hit_since_switch"] == pytest.approx(1.5) and d["hit_switch_to_meet"] == pytest.approx(3.0)
    assert d["hit_dist_at_switch"] == pytest.approx(5.0)                       # 3-4-5-driehoek
    d = collision_details(dict(kind="pedestrian", index=0, time=4.0, speed=0.4), [q], True, log)
    assert d["hit_passive"] == 0 and d["hit_doubled"] == 0
    assert np.isnan(collision_details(dict(kind="static", index=-1, time=4.0, speed=0.4), [q], True, log)["hit_ped"])


@pytest.mark.parametrize("planner", ["mppi_cv", "dwa_cv"])
def test_run_zonder_obstakels_haalt_doel(planner):
    m, log = run(make_world("S0", 1020), planner)
    assert m["success"] == 1 and m["collision_ped"] + m["collision_static"] + m["timeout"] == 0
    assert m["travel_time"] == pytest.approx((len(log["state"]) - 1) * C.DT)
    assert np.isnan(m["d_min"])


def test_run_is_reproduceerbaar_en_planner_verandert_de_wereld_niet(monkeypatch):
    monkeypatch.setattr(simulate, "STEPS", 60)
    w = make_world("S3", 1001)
    (a, la), (b, lb), (_, lc) = run(w, "mppi_cv"), run(w, "mppi_cv"), run(w, "dwa_cv")
    assert np.array_equal(la["state"], lb["state"]) and a["d_min"] == b["d_min"]
    assert np.array_equal(la["peds"], lc["peds"], equal_nan=True) and np.array_equal(la["path"], lc["path"])


def test_oracle_gelijk_aan_cv_zonder_voetgangers(monkeypatch):
    monkeypatch.setattr(simulate, "STEPS", 40)
    w = make_world("S1", 1001)
    assert np.array_equal(run(w, "mppi_cv")[1]["state"], run(w, "mppi_oracle")[1]["state"])


def test_aantal_runs_klopt_met_de_scope():
    assert len(run_all.jobs_e1(range(100))) == 1200 and len(run_all.jobs_e2(range(100))) == 2200
    assert sum(j["planner"] == "mppi_cv" for j in run_all.jobs_e2(range(100))) == 1700
    keys = [run_all.key_of(j) for j in run_all.jobs_e2(range(3)) + run_all.jobs_e1(range(3))]
    assert len(set(keys)) == len(keys)
    tune = run_all.jobs_tune(C.TUNE_SEEDS)
    assert sum(j["planner"] == "mppi_cv" for j in tune) == sum(j["planner"] == "dwa_cv" for j in tune)
    assert not set(C.TUNE_SEEDS) & set(range(C.EVAL_SEEDS))


@pytest.fixture
def fast(monkeypatch):
    """Vervang de echte run door een namaakrun en houd bij wat er draait."""
    started = []

    def fake(item):
        started.append(run_all.key_of(item))
        if item["seed"] == 1 and item["scenario"] == "S2" and fake.broken:
            return {k: item[k] for k in run_all.KEY}, None, "Traceback: kapot"
        row = {k: item[k] for k in run_all.KEY}
        row.update({k: 0 for k in run_all.METRICS}, outcome="goal", success=1, travel_time=20, wall_s=1)
        return row, dict(state=np.zeros((2, 4))), None
    fake.broken = True
    monkeypatch.setattr(run_all, "one_run", fake)
    return started, fake


def rows(folder):
    with open(os.path.join(folder, "runs.csv")) as f:
        return list(csv.DictReader(f))


def test_hervatten_na_onderbreking_en_fout(tmp_path, fast):
    started, fake = fast
    folder, jobs = str(tmp_path / "e1"), run_all.jobs_e1(range(2))
    run_all.execute("e1", jobs[:5], folder, 1)                      # 'afgebroken' na 5 runs
    with open(os.path.join(folder, "runs.csv"), "a") as f:
        f.write("e1,S1,mppi_cv,0")                                  # halve regel door stroomuitval
    started.clear()
    errors = run_all.execute("e1", jobs, folder, 1)
    assert len(started) == 19 and not {run_all.key_of(j) for j in jobs[:5]} & set(started)
    assert errors == 3 and len(rows(folder)) == 21                  # fouten stoppen het experiment niet
    assert "kapot" in open(os.path.join(folder, "errors.log")).read()
    started.clear()
    fake.broken = False
    assert run_all.execute("e1", jobs, folder, 1) == 0
    assert len(started) == 3 and len({run_all.key_of(r) for r in rows(folder)}) == 24
    started.clear()
    run_all.execute("e1", jobs, folder, 1)
    assert started == []
    meta = json.load(open(os.path.join(folder, "meta.json")))
    assert len(meta["sessions"]) == 4 and meta["config"]["D_SAFE"] == C.D_SAFE


def test_andere_instellingen_worden_geweigerd(tmp_path, fast, monkeypatch):
    folder, jobs = str(tmp_path / "e1"), run_all.jobs_e1(range(1))
    run_all.execute("e1", jobs, folder, 1)
    monkeypatch.setattr(C, "W_LATERAL", 123.0)
    with pytest.raises(SystemExit):
        run_all.execute("e1", jobs, folder, 1)
    assert len(rows(folder)) == 12
    run_all.execute("e1", jobs, folder, 1, fresh=True)
    assert len([d for d in os.listdir(tmp_path) if d.startswith("e1_oud")]) == 1


def test_e2_neemt_standaardrun_uit_e1_over(tmp_path, fast):
    started, _ = fast
    run_all.execute("e1", run_all.jobs_e1(range(1)), str(tmp_path / "e1"), 1)
    started.clear()
    run_all.execute("e2", run_all.jobs_e2(range(1)), str(tmp_path / "e2"), 1, reuse=str(tmp_path / "e1"))
    assert len(started) == 20 and len(rows(str(tmp_path / "e2"))) == 22       # 2 standaardruns hergebruikt


def test_oracle_gap_per_marge(tmp_path):
    from analyze import analyze_e2_oracle
    base = dict(scenario="S3", param="d_safe", d_safe=0.25)
    data = [dict(base, planner=pl, seed=s, success=int(not hit), collision_ped=int(hit))
            for pl, hits in (("mppi_cv", (1, 1, 1, 0)), ("mppi_oracle", (0, 0, 1, 0))) for s, hit in enumerate(hits)]
    data += [dict(r, param="lam", success=0) for r in data]                    # hoort niet mee te tellen
    analyze_e2_oracle(data, str(tmp_path))
    with open(tmp_path / "tables" / "e2_oracle_d_safe.csv") as f:
        (r,) = csv.DictReader(f)
    assert r["pairs"] == "4" and r["Oracle gap [pp]"] == "50.0"
    assert (r["only MPPI-CV collides"], r["only oracle collides"], r["McNemar p (coll. ped.)"]) == ("2", "0", "0.5000")
    assert (tmp_path / "figures" / "e2_oracle_d_safe.pdf").exists()


def test_afstelcriterium():
    def r(w, planner, i, success, t):
        return dict(param=f"w{w}", planner=planner, value=str(i), success=str(success),
                    outcome="goal" if success else "timeout", travel_time=str(t))
    data = [r(0, "mppi_cv", 0, 1, 20), r(0, "mppi_cv", 1, 1, 19), r(0, "dwa_cv", 0, 0, 0), r(0, "dwa_cv", 1, 0, 0),
            r(1, "mppi_cv", 0, 1, 25), r(1, "mppi_cv", 1, 0, 0), r(1, "dwa_cv", 0, 1, 30), r(1, "dwa_cv", 1, 1, 28)]
    w, best, _ = run_all.choose_best(data, [None, None], dict(mppi_cv=[0, 1], dwa_cv=[0, 1]))
    assert w == 1 and best == dict(mppi_cv=0, dwa_cv=1)             # set 0 is alleen goed voor MPPI


def test_echte_run_via_run_all_gebruikt_opties_en_herstelt_gewichten(monkeypatch):
    monkeypatch.setattr(simulate, "STEPS", 5)
    before = C.W_LATERAL
    row, log, error = run_all.one_run(run_all.job("tune", "S3", "mppi_cv", 1001, "w0", 0, dict(lam=0.7, sigma=(1, 0.3), N=12), (1, 2, 3)))
    assert error is None and (row["lam"], row["N"], row["w_lateral"], row["sigma_delta"]) == (0.7, 12, 2, 0.3)
    assert C.W_LATERAL == before and set(row) <= set(run_all.COLUMNS) and len(log["state"]) == 6
    _, _, error = run_all.one_run(run_all.job("e1", "S9", "mppi_cv", 1))
    assert "Traceback" in error
