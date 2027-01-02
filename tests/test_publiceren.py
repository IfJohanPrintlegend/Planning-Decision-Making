"""publish_results.py deelt alleen complete resultaten die bij config.py horen."""
import csv
import os
import config as C
import pytest
import publish_results as pub
import run_all


@pytest.fixture
def results(tmp_path):
    plan = dict(tune=run_all.jobs_tune([1000]), e1=run_all.jobs_e1([0]), e2=run_all.jobs_e2([0]), timing=run_all.jobs_timing([0]))
    for e, jobs in plan.items():
        folder = str(tmp_path / e)
        run_all.prepare(folder, e, 1, False)
        with open(os.path.join(folder, "runs.csv"), "a", newline="") as f:
            csv.DictWriter(f, run_all.COLUMNS).writerows(
                dict({k: 0 for k in run_all.METRICS}, wall_s=1, **{k: j[k] for k in run_all.KEY}) for j in jobs)
    for name in ("tables/e1.csv", "tables/e1.tex", "figures/e1.pdf"):
        (tmp_path / name).parent.mkdir(exist_ok=True)
        (tmp_path / name).write_text("x")
    return tmp_path, plan


def test_complete_resultaten_worden_gekopieerd_zonder_trajecten(results):
    source, plan = results
    target = str(source / "uit")
    assert pub.publish(str(source), target, plan) == 0
    assert pub.publish(str(source), target, plan) == 0                    # nog een keer mag
    assert sorted(os.listdir(target)) == ["README.md", "e1", "e2", "figures", "tables", "timing", "tune"]
    assert sorted(os.listdir(os.path.join(target, "e1"))) == ["meta.json", "runs.csv"]
    assert "tables/e1.csv" in open(os.path.join(target, "README.md")).read()


def test_onvolledige_of_verouderde_resultaten_worden_geweigerd(results, monkeypatch):
    source, plan = results
    more = dict(plan, e1=plan["e1"] + run_all.jobs_e1([1]))
    assert pub.publish(str(source), str(source / "uit"), more) == 1
    monkeypatch.setattr(C, "W_LATERAL", 123.0)                            # ná de runs aangepast
    problems = pub.check(str(source), plan)
    assert len(problems) == 3 and not any("tune" in p for p in problems)
    assert not (source / "uit").exists()


def test_andere_map_wordt_niet_overschreven(results):
    source, plan = results
    (source / "uit").mkdir()
    (source / "uit" / "eigen.txt").write_text("bewaren")
    assert pub.publish(str(source), str(source / "uit"), plan) == 1
    assert (source / "uit" / "eigen.txt").read_text() == "bewaren"
