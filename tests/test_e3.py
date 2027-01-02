"""Vervolgexperiment E3: gedrag, seeds, hoofdtoets, en E1/E2 blijven gelijk."""
import json
import os
import config as C
import numpy as np
import pytest
import run_all
from analyze_e3 import analyze, compare
from pedestrian import ConstantVelocity, Crowd, Oracle, Pedestrian, with_behaviour

WALKER = Pedestrian(s_cross=5.0, cross=(4.0, 4.0), direction=(1.0, 0.0), speed=0.3, before=1.5, after=1.2,
                    t_meet=8.0, t_switch=5.0)          # vertrekt op t = 3; f = (8 - 5) * 0.3 / 1.5 = 0.6
T = np.arange(0, 160) * C.DT


def track(behaviour):
    (q,), factor = with_behaviour([WALKER], behaviour)
    return q, q.state(T, factor != 1, factor)


def test_x1_is_s2_en_x2_is_s3():
    for behaviour, doubling in (("x1", False), ("x2", True)):
        q, (pos, vel) = track(behaviour)
        old_pos, old_vel = WALKER.state(T, doubling)
        assert q == WALKER
        assert np.array_equal(pos, old_pos, equal_nan=True) and np.array_equal(vel, old_vel, equal_nan=True)


def test_x3_loopt_drie_keer_zo_snel():
    _, (pos, vel) = track("x3")
    assert vel[49, 0] == pytest.approx(0.3) and vel[51, 0] == pytest.approx(0.9)
    assert pos[60, 0] == pytest.approx(2.5 + 0.6 + 0.9)                       # 2 s gewoon, 1 s verdrievoudigd


def test_omkeren_gebeurt_na_het_kruispunt_en_hij_steekt_opnieuw_over():
    q, (pos, vel) = track("reverse")
    assert q.t_switch == pytest.approx(8.0 + 0.6 * C.E3_REVERSE_WINDOW)
    k = int(round(q.t_switch / C.DT))
    assert np.nanmax(pos[:, 0]) == pytest.approx(4.0 + 0.3 * (q.t_switch - 8.0), abs=0.031)
    assert vel[k + 1, 0] == pytest.approx(-0.3)
    back = int(round((2 * q.t_switch - 8.0) / C.DT))
    assert pos[back, 0] == pytest.approx(4.0, abs=0.02)                       # weer op het kruispunt
    assert np.isnan(pos[int((2 * q.t_switch - 3.0) / C.DT) + 2]).all()        # terug bij het begin: weg
    short = Pedestrian(5.0, (4.0, 4.0), (1.0, 0.0), 0.4, 2.0, 0.1, 8.0, 3.0)  # f = 1, lijn stopt na 0.25 s
    (r,), _ = with_behaviour([short], "reverse")
    assert 8.0 < r.t_switch < 8.0 + 0.1 / 0.4


def test_cv_ziet_omkeren_niet_aankomen_en_oracle_wel():
    (q,), factor = with_behaviour([WALKER], "reverse")
    crowd, k = Crowd([q], True, 200, factor), 84                              # 8.4 s, vlak voor het omkeren
    assert (ConstantVelocity().predict(crowd, k, 10)[0, -1] - crowd.pos[0, k])[0] > 0.29
    assert np.allclose(Oracle().predict(crowd, k, 10)[0], q.state(T[85:95], True, factor)[0])


def test_aantal_runs_en_seeds_zijn_nieuw_ook_na_opnieuw_trekken():
    jobs = run_all.jobs_e3(C.E3_SEEDS)
    assert len(jobs) == 6400 and len({run_all.key_of(j) for j in jobs}) == 6400
    earlier = {*range(C.EVAL_SEEDS), *range(1000, 1050), *C.TUNE_SEEDS, *C.QUICK_SEEDS, *C.E3_DEV_SEEDS}
    assert not {s % C.SEED_REDRAW for s in C.E3_SEEDS} & {s % C.SEED_REDRAW for s in earlier}


def test_eerdere_resultaten_horen_nog_bij_deze_instellingen():
    for e in ("e1", "e2", "timing"):
        with open(os.path.join(run_all.ROOT, "eindresultaten", e, "meta.json")) as f:
            assert json.load(f)["config_hash"] == run_all.config_hash(e)
    assert "met_after_change" not in run_all.columns("e1") and run_all.columns("e1") == run_all.COLUMNS


def test_ontmoeting_na_de_verandering():
    state = np.tile([2.0, 2.0, 0.0, 0.0], (100, 1))
    near = np.tile([2.0 + C.CAR_FRONT + C.PED_RADIUS + 0.5, 2.0], (100, 1))
    far, early = near + [3.0, 0], near.copy()
    early[50:] = np.nan                                                       # al weg voordat hij verandert
    log = dict(state=state, peds=np.stack([near, far, early], 1), t_switch=np.array([5.0, 5.0, 6.0]))
    out = run_all.after_change(log)
    assert out["met_after_change"] == 1 and out["d_min_after_change"] == pytest.approx(0.5)


def rows(cv, oracle, passive=()):
    return [dict(scenario="S3", param="x2", d_safe=0.0, planner=pl, seed=s, collision_ped=h,
                 hit_passive=(float(s in passive) if h else np.nan))
            for pl, hits in (("mppi_cv", cv), ("mppi_oracle", oracle)) for s, h in enumerate(hits)]


def test_hoofdtoets_met_de_hand_nagerekend():
    r = compare(rows([1, 1, 1, 1, 1, 1, 0, 0], [1, 0, 0, 0, 0, 0, 0, 0], passive=(1,)), "x2", 0.0)
    assert (r["only MPPI-CV collides"], r["only oracle collides"], r["McNemar p"]) == (5, 0, "0.0625")
    assert r["Difference [pp]"] == 62.5 and r["MPPI-CV passive"] == 1 and r["McNemar p, without passive"] == "0.125"
    assert compare([], "x2", 0.0) is None


def test_echte_runs_en_analyse(tmp_path, monkeypatch):
    import simulate
    monkeypatch.setattr(simulate, "STEPS", 5)
    jobs = [j for j in run_all.jobs_e3([C.E3_DEV_SEEDS[0]])]
    run_all.execute("e3", jobs, str(tmp_path / "e3"), 1)
    done = run_all.read_rows(str(tmp_path / "e3"))
    assert len(done) == 16 and set(done[0]) == set(run_all.E3_COLUMNS)
    analyze(str(tmp_path))
    for name in ("tables/e3_primary.csv", "tables/e3_collisions.tex", "tables/e3_overview.csv", "figures/e3_collisions.pdf"):
        assert (tmp_path / name).exists()
