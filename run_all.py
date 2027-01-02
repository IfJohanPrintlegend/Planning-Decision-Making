"""
run_all.py -- ALLE EXPERIMENTEN STARTEN
=======================================
    python run_all.py --experiment all --workers 4          # E1 + E2 + analyse
    python run_all.py --experiment all --quick              # rooktest, 2 seeds, naar results/quick/
    python run_all.py --experiment tune --workers 4         # afstellen, schrijft results/tune/best.json
    python run_all.py --experiment timing                   # rekentijd, altijd 1 worker
    python run_all.py --experiment e3 --workers 4           # vervolgexperiment, naar results/vervolg/
    python run_all.py --experiment analyze                  # alleen tabellen en figuren opnieuw

Elke run is één regel in results/<experiment>/runs.csv en wordt direct weggeschreven. Start je
hetzelfde commando nog een keer, dan worden bestaande runs overgeslagen. Zijn de instellingen in
config.py intussen veranderd, dan stopt het script: oude en nieuwe runs mogen niet door elkaar.
Met --fresh gaat de oude map opzij (runs worden nooit gewist). Kolommen: docs/resultaten_formaat.md.
"""
import argparse
import csv
import datetime
import hashlib
import json
import os
import platform
import subprocess
import sys
import time
import traceback
from dataclasses import replace
from importlib.metadata import version
from multiprocessing import get_context
import config as C
import numpy as np

ROOT = os.path.dirname(os.path.abspath(__file__))
KEY = ("experiment", "scenario", "planner", "seed", "param", "value")
SETTINGS = ("K", "N", "lam", "sigma_a", "sigma_delta", "d_safe", "w_progress", "w_lateral", "w_ped",
            "dwa_n_speed", "dwa_n_steer")
METRICS = ("outcome", "success", "collision_ped", "collision_static", "timeout", "d_min", "travel_time", "end_time",
           "plan_ms_mean", "plan_ms_p95", "rrt_length", "path_length", "rrt_time", "smooth_time", "redraws",
           "encounters", "progress", "ess_median", "hit_time", "hit_ped", "hit_speed", "hit_passive", "hit_doubled",
           "hit_since_switch", "hit_switch_to_meet", "hit_dist_at_switch")
COLUMNS = KEY + SETTINGS + METRICS + ("wall_s",)
E3_COLUMNS = COLUMNS + ("met_after_change", "d_min_after_change")       # alleen in results/vervolg/e3
SCENARIOS, PLANNERS = ("S0", "S1", "S2", "S3"), ("mppi_cv", "mppi_oracle", "dwa_cv")


# ---------------------------------------------------------------------------- welke runs
def job(experiment, scenario, planner, seed, param="default", value="", options=None, weights=None):
    return dict(experiment=experiment, scenario=scenario, planner=planner, seed=int(seed), param=param,
                value=str(value), options=options or {}, weights=weights)


def jobs_e1(seeds):
    return [job("e1", sc, pl, s) for s in seeds for sc in SCENARIOS for pl in PLANNERS]


def jobs_e2(seeds):
    """MPPI-CV: standaardinstelling plus 4 x 4 afwijkende waarden. MPPI-oracle: alleen de d_safe-reeks, om te
    zien bij welke marge voorspelfouten tot botsingen leiden. De standaardruns zijn gelijk aan E1 in S3."""
    defaults = dict(d_safe=C.D_SAFE, lam=C.LAMBDA, N=C.N, K=C.K)
    out = []
    for s in seeds:
        out.append(job("e2", "S3", "mppi_cv", s))
        for name, values in C.E2_VALUES.items():
            if values[len(values) // 2] != defaults[name]:
                raise ValueError(f"E2_VALUES['{name}'] heeft de standaardwaarde {defaults[name]} niet in het midden")
            out += [job("e2", "S3", "mppi_cv", s, name, v, {name: v}) for v in values if v != defaults[name]]
        out.append(job("e2", "S3", "mppi_oracle", s))
        out += [job("e2", "S3", "mppi_oracle", s, "d_safe", v, dict(d_safe=v))
                for v in C.E2_VALUES["d_safe"] if v != C.D_SAFE]
    return out


def jobs_tune(seeds):
    out = []
    for s in seeds:
        for sc in ("S2", "S3"):
            for w, weights in enumerate(C.TUNE_WEIGHTS):
                for planner, own in (("mppi_cv", C.TUNE_MPPI), ("dwa_cv", C.TUNE_DWA)):
                    out += [job("tune", sc, planner, s, f"w{w}", i, o, weights) for i, o in enumerate(own)]
    return out


def jobs_e3(seeds):
    """Vervolgexperiment: 4 gedragingen x 2 marges x MPPI-CV en MPPI-oracle, in de omgeving van S3.
    param = gedrag, value = d_safe."""
    return [job("e3", "S3", pl, s, b, d, dict(d_safe=d)) for s in seeds for b in C.E3_BEHAVIOURS
            for d in C.E3_D_SAFE for pl in ("mppi_cv", "mppi_oracle")]


def after_change(log):
    """E3: hoeveel voetgangers kwamen nog dicht bij de auto nadat hun gedrag veranderde, en hoe dicht?
    Berekend op de regelstappen (0.1 s), met de rechthoek van de auto en de schijf van de voetganger."""
    x = log["state"]
    d = log["peds"] - x[:, None, :2]
    cos, sin = np.cos(x[:, 2])[:, None], np.sin(x[:, 2])[:, None]
    along, across = cos * d[..., 0] + sin * d[..., 1], -sin * d[..., 0] + cos * d[..., 1]
    ox = np.maximum(C.CAR_REAR - along, along - C.CAR_FRONT)
    oy = np.abs(across) - C.CAR_HALF_WIDTH
    gap = np.hypot(np.maximum(ox, 0), np.maximum(oy, 0)) + np.minimum(np.maximum(ox, oy), 0) - C.PED_RADIUS
    late = np.arange(len(x))[:, None] * C.DT >= log["t_switch"][None]
    gap = np.where(late & np.isfinite(gap), gap, np.inf).min(0)
    return dict(met_after_change=int((gap < C.ENCOUNTER_DIST).sum()),
                d_min_after_change=float(gap.min()) if np.isfinite(gap).any() else np.nan)


def jobs_timing(seeds):
    """Alle instellingen waarvan de rekentijd in het verslag komt, in S3 (drie voetgangers)."""
    out = [job("timing", "S3", "dwa_cv", s) for s in seeds]
    return out + [dict(j, experiment="timing") for j in jobs_e2(seeds) if j["planner"] == "mppi_cv"]


# ---------------------------------------------------------------------------- een run
_worlds = {}


def one_run(item):
    """Draait in een worker. Geeft (rij, log, foutmelding)."""
    from pedestrian import with_behaviour
    from simulate import PLANNERS as CLASSES, run
    from world import make_world
    tic = time.perf_counter()
    row = {k: item[k] for k in KEY}
    saved = C.W_PROGRESS, C.W_LATERAL, C.W_PED
    try:
        if item["weights"]:
            C.W_PROGRESS, C.W_LATERAL, C.W_PED = item["weights"]
        o, mppi = item["options"], item["planner"].startswith("mppi")
        sigma = o.get("sigma", (C.SIGMA_A, C.SIGMA_DELTA)) if mppi else ("", "")
        row.update(d_safe=o.get("d_safe", C.D_SAFE), w_progress=C.W_PROGRESS, w_lateral=C.W_LATERAL, w_ped=C.W_PED,
                   sigma_a=sigma[0], sigma_delta=sigma[1], lam=o.get("lam", C.LAMBDA) if mppi else "",
                   N=o.get("N", C.N if mppi else C.DWA_N),
                   dwa_n_speed="" if mppi else o.get("n_speed", C.DWA_N_SPEED),
                   dwa_n_steer="" if mppi else o.get("n_steer", C.DWA_N_STEER))
        row["K"] = o.get("K", C.K) if mppi else row["dwa_n_speed"] * row["dwa_n_steer"]
        assert item["planner"] in CLASSES
        name = (item["scenario"], item["seed"])
        if name not in _worlds:                     # dezelfde wereld voor alle planners: één keer maken
            if len(_worlds) > 3:
                _worlds.pop(next(iter(_worlds)))
            _worlds[name] = make_world(*name)
        world = _worlds[name]
        if item["experiment"] == "e3":
            peds, factor = with_behaviour(world.pedestrians, item["param"])
            world = replace(world, pedestrians=peds, factor=factor)
        metrics, log = run(world, item["planner"], **o)
        row.update(metrics, wall_s=time.perf_counter() - tic)
        if item["experiment"] == "e3":
            row.update(after_change(log))
        return row, log, None
    except Exception:
        return row, None, traceback.format_exc()
    finally:
        C.W_PROGRESS, C.W_LATERAL, C.W_PED = saved


def run_batch(batch):
    return [one_run(item) for item in batch]


# ---------------------------------------------------------------------------- opslag
def config_values():
    return {k: np.asarray(v).tolist() if isinstance(v, (np.ndarray, tuple, list)) and k != "TUNE_MPPI"
            and k != "TUNE_DWA" and k != "WALLS" else v for k, v in vars(C).items() if k.isupper()}


def config_hash(experiment):
    """Hash van alle instellingen die een run van dit experiment kunnen veranderen."""
    skip = {"EVAL_SEEDS", "TUNE_SEEDS", "TIMING_SEEDS", "QUICK_SEEDS", "E3_SEEDS", "E3_DEV_SEEDS"}
    if experiment in ("e1", "e3"):
        skip |= {"E2_VALUES"}
    if experiment != "e3":                  # zo blijven de hashes van de eerdere experimenten gelijk
        skip |= {k for k in vars(C) if k.startswith("E3_")}
    if experiment != "tune":
        skip |= {"TUNE_WEIGHTS", "TUNE_MPPI", "TUNE_DWA"}
    values = {k: v for k, v in config_values().items() if k not in skip}
    return hashlib.sha256(json.dumps(values, sort_keys=True, default=str).encode()).hexdigest()[:12]


def git(*args):
    try:
        return subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "onbekend"


def read_rows(folder):
    path = os.path.join(folder, "runs.csv")
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        # een halve laatste regel (stroomuitval) heeft lege velden: die run wordt opnieuw gedaan
        return [r for r in csv.DictReader(f) if None not in r.values() and r.get("wall_s")]


def columns(experiment):
    return E3_COLUMNS if experiment == "e3" else COLUMNS


def key_of(row):
    return tuple(str(row[k]) for k in KEY)


def prepare(folder, experiment, workers, fresh):
    """Maak de map klaar en geef de bestaande rijen terug. Weigert andere instellingen."""
    meta_path, code = os.path.join(folder, "meta.json"), config_hash(experiment)
    sessions = []
    if os.path.exists(meta_path):
        with open(meta_path) as f:
            old = json.load(f)
        if fresh:
            target = f"{folder}_oud_{datetime.datetime.now():%Y%m%d_%H%M%S}"
            os.rename(folder, target)
            print(f"oude resultaten verplaatst naar {target}")
        elif old["config_hash"] != code:
            sys.exit(f"STOP: {folder} bevat runs met andere instellingen dan config.py nu heeft.\n"
                     f"Zet config.py terug, of begin opnieuw met --fresh (de oude map blijft bewaard).")
        else:
            sessions = old["sessions"]
            if sessions[-1]["git_commit"] != git("rev-parse", "HEAD"):
                print("LET OP: de code heeft een andere git-commit dan bij de bestaande runs.")
    os.makedirs(os.path.join(folder, "traj"), exist_ok=True)
    sessions.append(dict(date=datetime.datetime.now().isoformat(timespec="seconds"), workers=workers,
                         git_commit=git("rev-parse", "HEAD"), git_branch=git("rev-parse", "--abbrev-ref", "HEAD"),
                         uncommitted_changes=git("status", "--porcelain", "--untracked-files=no") != "",
                         command=" ".join(sys.argv)))
    meta = dict(experiment=experiment, config_hash=code, python=platform.python_version(), system=platform.platform(),
                packages={k: version(k) for k in ("numpy", "pybullet", "matplotlib")},
                sessions=sessions, config=config_values())
    with open(meta_path, "w") as f:
        json.dump(meta, f, indent=1, default=str)
    rows = read_rows(folder)
    with open(os.path.join(folder, "runs.csv"), "w", newline="") as f:      # laat een halve regel weg
        w = csv.DictWriter(f, columns(experiment))
        w.writeheader()
        w.writerows(rows)
    return rows


def traj_name(row):
    return f"{row['scenario']}_{row['planner']}_{row['param']}{row['value']}_{int(row['seed']):04d}.npz"


def progress(done, total, start, errors):
    spent = time.time() - start
    left = spent / done * (total - done) if done else 0
    bar = "#" * int(30 * done / total)
    text = f"[{bar:30s}] {done}/{total}  nog ca. {datetime.timedelta(seconds=int(left))}  fouten: {errors}"
    print("\r" + text, end="", flush=True) if sys.stdout.isatty() else print(text, flush=True)


def execute(experiment, jobs, folder, workers, fresh=False, reuse=None):
    """Draai alle ontbrekende runs. reuse: map met E1-runs waarvan de standaardrun gelijk is aan E2."""
    have = prepare(folder, experiment, workers, fresh)
    done = {key_of(r) for r in have}
    todo = [j for j in jobs if key_of(j) not in done]
    print(f"{experiment}: {len(jobs)} runs, {len(jobs) - len(todo)} al klaar, {workers} worker(s)")
    runs_file = open(os.path.join(folder, "runs.csv"), "a", newline="")
    writer = csv.DictWriter(runs_file, columns(experiment))

    if reuse and os.path.exists(os.path.join(reuse, "meta.json")):
        with open(os.path.join(reuse, "meta.json")) as f:
            same = json.load(f)["config_hash"] == config_hash("e1")
        e1 = {(r["planner"], r["seed"]): r for r in read_rows(reuse) if same and r["scenario"] == "S3"}
        copied = [j for j in todo if j["param"] == "default" and (j["planner"], str(j["seed"])) in e1]
        for j in copied:
            writer.writerow(dict(e1[j["planner"], str(j["seed"])], experiment="e2"))
        todo = [j for j in todo if j not in copied]
        print(f"  {len(copied)} standaardruns overgenomen uit E1")

    # runs van dezelfde wereld samen naar één worker: die maakt de wereld dan één keer
    groups = {}
    for j in todo:
        groups.setdefault((j["seed"], j["scenario"]), []).append(j)
    batches = [g[i:i + 6] for g in groups.values() for i in range(0, len(g), 6)]
    errors, count, start, shown = 0, 0, time.time(), 0.0

    def store(results):
        nonlocal errors, count, shown
        for row, log, error in results:
            count += 1
            if error:
                errors += 1
                with open(os.path.join(folder, "errors.log"), "a") as f:
                    f.write(f"--- {row}\n{error}\n")
            else:
                np.savez_compressed(os.path.join(folder, "traj", traj_name(row)),
                                    **{k: v.astype(np.float32) for k, v in log.items()})
                writer.writerow(row)
        runs_file.flush()
        if sys.stdout.isatty() or time.time() - shown > 15 or count == len(todo):
            shown = time.time()
            progress(count, len(todo), start, errors)

    try:
        if workers == 1:
            for b in batches:
                store(run_batch(b))
        else:
            with get_context("spawn").Pool(workers) as pool:
                for results in pool.imap_unordered(run_batch, batches):
                    store(results)
    finally:
        runs_file.close()
    print(f"\n{experiment}: klaar in {datetime.timedelta(seconds=int(time.time() - start))}, {errors} fouten"
          + (f" (zie {folder}/errors.log; start opnieuw om ze nog eens te proberen)" if errors else ""))
    return errors


# ---------------------------------------------------------------------------- afstellen
def choose_best(rows, weights, own):
    """Afstelcriterium (vooraf vastgelegd): hoogste success rate over S2 en S3 samen, bij gelijkspel
    de kortste mediane travel time.
    1. Per gewichtenset: neem van elke planner de beste eigen instelling.
    2. Kies de gewichtenset met het hoogste gemiddelde van die twee, zodat geen planner voorgaat.
    3. Binnen die set krijgt elke planner zijn eigen beste instelling."""
    def score(w, planner, i):
        g = [r for r in rows if (r["param"], r["planner"], r["value"]) == (f"w{w}", planner, str(i))]
        times = [float(r["travel_time"]) for r in g if r["outcome"] == "goal"]
        if not g:
            return (-1.0, 0.0)
        return (round(float(np.mean([float(r["success"]) for r in g])), 9), -float(np.median(times)) if times else -1e9)

    table = {(w, pl, i): score(w, pl, i) for w in range(len(weights)) for pl in own for i in range(len(own[pl]))}
    best = {(w, pl): max(range(len(own[pl])), key=lambda i: table[w, pl, i]) for w in range(len(weights)) for pl in own}

    def weight_score(w):
        pairs = [table[w, pl, best[w, pl]] for pl in own]
        return tuple(np.round(np.mean(pairs, axis=0), 9))
    w = max(range(len(weights)), key=weight_score)
    return w, {pl: best[w, pl] for pl in own}, table


def write_best(folder):
    own = {"mppi_cv": C.TUNE_MPPI, "dwa_cv": C.TUNE_DWA}
    w, choice, table = choose_best(read_rows(folder), C.TUNE_WEIGHTS, own)
    m, d = own["mppi_cv"][choice["mppi_cv"]], own["dwa_cv"][choice["dwa_cv"]]
    config = dict(zip(("W_PROGRESS", "W_LATERAL", "W_PED"), C.TUNE_WEIGHTS[w]), LAMBDA=m["lam"], SIGMA_A=m["sigma"][0],
                  SIGMA_DELTA=m["sigma"][1], DWA_N=d["N"], DWA_N_SPEED=d["n_speed"], DWA_N_STEER=d["n_steer"])
    ranking = [dict(planner=pl, weights=C.TUNE_WEIGHTS[a], settings=own[pl][i], success_rate=s[0],
                    median_travel_time=-s[1]) for (a, pl, i), s in sorted(table.items(), key=lambda kv: kv[1], reverse=True)]
    with open(os.path.join(folder, "best.json"), "w") as f:
        json.dump(dict(config=config, criterium=choose_best.__doc__, ranking=ranking), f, indent=1)
    print(f"Voorstel in {folder}/best.json. Zet deze regels zelf in config.py:")
    for k, v in config.items():
        print(f"  {k} = {v}")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Experimenten van groep 30", formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("--experiment", required=True, choices=["tune", "e1", "e2", "timing", "analyze", "all", "e3"],
                    help="all = e1 + e2 + analyze; e3 = vervolgexperiment met eigen analyse")
    ap.add_argument("--workers", type=int, default=4, help="aantal runs tegelijk (standaard 4)")
    ap.add_argument("--quick", action="store_true", help="rooktest met 2 seeds, naar results/quick/")
    ap.add_argument("--seeds", type=int, help=f"aantal seeds (standaard {C.EVAL_SEEDS} voor e1 en e2)")
    ap.add_argument("--fresh", action="store_true", help="begin opnieuw; de oude map wordt hernoemd, niet gewist")
    ap.add_argument("--out", default=os.path.join(ROOT, "results"), help="uitvoermap")
    args = ap.parse_args(argv)
    if args.workers < 1 or (args.seeds is not None and args.seeds < 1):
        ap.error("--workers en --seeds moeten minstens 1 zijn")
    out = os.path.join(args.out, "quick") if args.quick else args.out
    n = args.seeds
    if (n or C.EVAL_SEEDS) > min(C.TUNE_SEEDS):
        ap.error("de evaluatieseeds zouden de tuning-seeds overlappen")
    seeds, errors = range(n or C.EVAL_SEEDS), 0
    if args.quick:
        n = min(n or 2, len(C.QUICK_SEEDS))
        seeds = C.QUICK_SEEDS[:n]
    folder = lambda e: os.path.join(out, e)                                      # noqa: E731
    if args.experiment == "tune":
        errors += execute("tune", jobs_tune(C.TUNE_SEEDS[:n]), folder("tune"), args.workers, args.fresh)
        write_best(folder("tune"))
    if args.experiment in ("e1", "all"):
        errors += execute("e1", jobs_e1(seeds), folder("e1"), args.workers, args.fresh)
    if args.experiment in ("e2", "all"):
        errors += execute("e2", jobs_e2(seeds), folder("e2"), args.workers, args.fresh, reuse=folder("e1"))
    if args.experiment == "timing":
        if args.workers != 1:
            print("timing draait altijd met 1 worker, zodat runs elkaar niet vertragen")
        errors += execute("timing", jobs_timing(C.TIMING_SEEDS[:n]), folder("timing"), 1, args.fresh)
    if args.experiment == "e3":
        import analyze_e3
        follow = os.path.join(out, "vervolg")
        seeds = C.E3_DEV_SEEDS[:n] if args.quick else C.E3_SEEDS[:n]
        errors += execute("e3", jobs_e3(seeds), os.path.join(follow, "e3"), args.workers, args.fresh)
        analyze_e3.analyze(follow)
    if args.experiment in ("analyze", "all", "timing"):
        from analyze import analyze
        analyze(out)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
