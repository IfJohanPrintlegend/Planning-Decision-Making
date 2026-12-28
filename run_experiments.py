"""
run_experiments.py -- ALLE EXPERIMENTEN
=======================================
Draait runs zonder venster, parallel, en schrijft per experiment een CSV in results/
(één regel per run, ook mislukte runs). Samenvatting met betrouwbaarheidsintervallen:
python run_experiments.py --summary, grafieken: python plots.py --experiments.

  E1 MPPI tegen DWA op dezelfde scenario's                (S0-S5)
  E2 invloed van het voetgangersgedrag                    (uit E1 en de ruisvariant)
  E3 veiligheidsmarge d_safe
  E4 aantal samples K en horizon N
  E5 oracle: MPPI met de echte toekomst van de voetganger
  TIMING rekentijd per planstap, één run tegelijk zodat runs elkaar niet vertragen

    python run_experiments.py --smoke          # 2 seeds, kleine controle
    python run_experiments.py                  # alles
    python run_experiments.py E1 E3 --seeds 40 --jobs 4
"""
import argparse
import csv
import os
import time
from multiprocessing import get_context

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")          # één thread per run: eerlijke rekentijden

import numpy as np                          # noqa: E402  (na het instellen van de threads)
import config as C                          # noqa: E402

DYNAMIC = ("S1", "S2", "S3", "S4", "S5")
D_SAFES = (0.0, 0.15, 0.3, 0.45, 0.6)
KS = (50, 100, 250, 500, 1000)
NS = (10, 15, 25, 35)


def scenarios(seeds, behaviours=DYNAMIC):
    """(gedrag, snelheid, seed). S0 heeft geen voetganger en dus maar één snelheid."""
    return [(b, v, s) for b in behaviours for v in (C.PED_SPEEDS[:1] if b == "S0" else C.PED_SPEEDS)
            for s in seeds]


def experiments(seeds):
    """Per experiment een lijst runs: (scenario, plannernaam, planner-opties, oracle, ruis)."""
    allsc, dyn = scenarios(seeds, ("S0",) + DYNAMIC), scenarios(seeds)
    half = scenarios(seeds[:max(1, len(seeds) // 2)])                    # E4 en E5: halve aantal seeds
    timing = scenarios(seeds[:2], ("S1", "S3"))
    settings = [dict(K=k) for k in KS] + [dict(N=n) for n in NS if n != C.N]
    return {
        "E1": [(sc, p, {}, False, z) for z in (False, True) for p in ("mppi", "dwa")
               for sc in (dyn if z else allsc)],
        "E3": [(sc, "mppi", dict(d_safe=d), False, True) for d in D_SAFES for sc in dyn],
        "E4": [(sc, "mppi", o, False, True) for o in settings for sc in half],
        "E5": [(sc, "mppi", dict(d_safe=d), o, False) for d in (0.0, C.D_SAFE) for o in (False, True)
               for sc in half],
        "TIMING": [(sc, "mppi", o, False, False) for o in settings for sc in timing]
                  + [(sc, "dwa", {}, False, False) for sc in timing],
    }


def one_run(job):
    from pedestrian import make_scenario
    from simulate import PLANNERS, run
    (behaviour, speed, seed), name, options, oracle, noise = job
    # +50000: de ruis van MPPI is los van de trekking van het scenario
    planner = PLANNERS[name](seed=50000 + seed, **options)
    return run(make_scenario(behaviour, seed, speed), planner, oracle=oracle, noise=noise)[0]


def wilson(k, n, z=1.96):
    """95%-betrouwbaarheidsinterval voor een percentage; werkt ook bij 0% en 100%."""
    if n == 0:
        return np.nan, np.nan
    p, d = k / n, 1 + z * z / n
    mid, half = (p + z * z / (2 * n)) / d, z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, mid - half), min(1.0, mid + half)


def load(name, folder="results"):
    """Lees een CSV als lijst dicts; getallen worden floats."""
    def convert(x):
        try:
            return float(x)
        except ValueError:
            return x
    with open(os.path.join(folder, name + ".csv")) as f:
        return [{k: convert(v) for k, v in row.items()} for row in csv.DictReader(f)]


def group(rows, *keys):
    out = {}
    for r in rows:
        out.setdefault(tuple(r[k] for k in keys), []).append(r)
    return dict(sorted(out.items(), key=lambda kv: tuple(map(str, kv[0]))))


def summary(name, keys, folder="results"):
    print(f"\n{name}: " + ", ".join(keys))
    print(f"{'':44s}{'n':>5s}{'succes':>8s}{'botsing (95% BI)':>22s}{'muur':>6s}{'timeout':>8s}"
          f"{'marge<' + str(C.D_EVAL):>10s}{'d_min':>7s}{'tijd':>7s}{'ms':>6s}")
    for key, rs in group(load(name, folder), *keys).items():
        n, k = len(rs), sum(r["collision_ped"] for r in rs)
        lo, hi = wilson(k, n)
        m = lambda c: np.mean([r[c] for r in rs])                       # noqa: E731
        clear, travel = [r["min_ped_clearance"] for r in rs], [r["travel_time"] for r in rs]
        print(f"{str(key):44s}{n:5d}{m('success'):8.1%}{k / n:8.1%} ({lo:5.1%}-{hi:5.1%}){m('collision_static'):6.1%}"
              f"{m('timeout'):8.1%}{m('margin_violation'):10.1%}{np.nanmedian(clear) if any(c == c for c in clear) else np.nan:7.2f}"
              f"{np.nanmedian(travel) if m('success') else np.nan:7.1f}{m('plan_ms_mean'):6.1f}")


def paired(folder="results"):
    """E1 per paar (zelfde scenario): wie botst waar de ander dat niet doet, en de reistijd
    alleen op scenario's die beide planners halen (anders vergelijk je ongelijke groepen)."""
    from math import comb
    print("\nE1 gepaard (zonder S0)")
    for noise in (0.0, 1.0):
        rows = {(r["planner"], r["behaviour"], r["nominal_speed"], r["seed"]): r
                for r in load("E1", folder) if r["noise"] == noise and r["behaviour"] != "S0"}
        pairs = [(r, rows[("dwa",) + k[1:]]) for k, r in rows.items() if k[0] == "mppi"]
        b = sum(m["collision_ped"] > d["collision_ped"] for m, d in pairs)
        c = sum(m["collision_ped"] < d["collision_ped"] for m, d in pairs)
        n = b + c                                                       # exacte tekentoets (McNemar)
        pval = min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)
        both = np.array([m["travel_time"] - d["travel_time"] for m, d in pairs if m["success"] and d["success"]])
        print(f"  ruis={int(noise)}: {len(pairs)} paren | alleen MPPI botst {b}, alleen DWA botst {c}, p={pval:.3f}"
              f" | reistijd MPPI-DWA {both.mean():+.2f} s +- {1.96 * both.std(ddof=1) / np.sqrt(len(both)):.2f}"
              f" (n={len(both)})")


SUMMARIES = [("E1", ("noise", "planner")), ("E1", ("noise", "planner", "behaviour")),
             ("E1", ("noise", "planner", "nominal_speed")), ("E3", ("planner", "d_safe")),
             ("E4", ("K", "N")), ("TIMING", ("planner", "K", "N")), ("E5", ("d_safe", "planner"))]


def main():
    ap = argparse.ArgumentParser(description="Draai de experimenten")
    ap.add_argument("names", nargs="*", help="bijv. E1 E3 (standaard: alles)")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", default="results")
    ap.add_argument("--smoke", action="store_true", help="2 seeds, naar results/smoke")
    ap.add_argument("--count", action="store_true", help="toon alleen het aantal runs")
    ap.add_argument("--summary", action="store_true", help="vat bestaande CSV's samen")
    args = ap.parse_args()
    if args.smoke:
        args.seeds, args.out = 2, os.path.join("results", "smoke")
    todo = {k: v for k, v in experiments(range(args.seeds)).items() if not args.names or k in args.names}
    if args.count:
        for name, jobs in todo.items():
            print(name, len(jobs))
        print("totaal", sum(map(len, todo.values())))
        return
    if not args.summary:
        os.makedirs(args.out, exist_ok=True)
        for name, jobs in todo.items():
            with get_context("spawn").Pool(1 if name == "TIMING" else args.jobs) as pool:
                tic, rows = time.time(), []
                for i, row in enumerate(pool.imap(one_run, jobs, chunksize=2), 1):
                    rows.append(row)
                    if i % 50 == 0 or i == len(jobs):
                        print(f"{name}: {i}/{len(jobs)}  ({time.time() - tic:.0f} s)", flush=True)
                with open(os.path.join(args.out, name + ".csv"), "w", newline="") as f:
                    writer = csv.DictWriter(f, rows[0].keys())
                    writer.writeheader()
                    writer.writerows(rows)
    for name, keys in SUMMARIES:
        if name in todo and os.path.exists(os.path.join(args.out, name + ".csv")):
            summary(name, keys, args.out)
    if "E1" in todo and os.path.exists(os.path.join(args.out, "E1.csv")):
        paired(args.out)


if __name__ == "__main__":
    main()
