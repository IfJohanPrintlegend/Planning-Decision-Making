"""Generate paired trials and execute them serially in PyBullet DIRECT."""
import argparse
import csv
from collections import Counter, defaultdict
from pathlib import Path
import time

import numpy as np

import config as C
from pedestrian import SCENARIOS, generate_scenario
from simulate import prepare_trial, run_trial


def design(experiment, scenarios, seeds, speeds, margins=(0., C.SAFETY_MARGIN, 0.30),
           counts=(125, C.K, 1000), horizons=(12, C.N, 35)):
    """Each default MPPI trial is shared by all applicable analyses."""
    for seed in dict.fromkeys(seeds):
        for name in dict.fromkeys(scenarios):
            absent = name == "S0"
            if absent and experiment in ("E3", "E4", "E5"):
                continue
            for speed in [None] if absent else dict.fromkeys(speeds):
                case = generate_scenario(name, seed, speed)
                yield case, "mppi", {}
                if experiment in ("E1", "all"):
                    yield case, "grid", {"planner_name": "grid"}
                if absent:
                    continue
                if experiment in ("E3", "all"):
                    for margin in dict.fromkeys(margins):
                        if margin != C.SAFETY_MARGIN:
                            yield case, "margin", {"margin": margin}
                if experiment in ("E4", "all"):
                    for count in dict.fromkeys(counts):
                        if count != C.K:
                            yield case, "samples", {"samples": count}
                    for horizon in dict.fromkeys(horizons):
                        if horizon != C.N:
                            yield case, "horizon", {"horizon": horizon}
                if experiment == "E5":
                    yield case, "oracle", {"oracle": True}


def summarize(rows):
    """Descriptive rates for every setting. Travel comparisons are paired in plots.py."""
    groups = defaultdict(list)
    keys = ("series", "scenario", "speed_nominal_m_s", "margin_m", "candidates", "horizon")
    for row in rows:
        groups[tuple(row[k] for k in keys)].append(row)
    for settings, group in groups.items():
        result = dict(zip(keys, settings))
        result["trials"] = len(group)
        for field in ("success", "collision", "timeout", "pedestrian_collision",
                      "static_collision", "violation", "min_clearance_m", "plan_mean_ms"):
            values = [float(row[field]) for row in group if row[field] not in ("", None)]
            label = field + "_rate" if field not in ("min_clearance_m", "plan_mean_ms") else "mean_" + field
            result[label] = np.mean(values) if values else None
        yield result


def completed_prefix(trials, output):
    """Refuse to mix a different trial order or recorded configuration into a CSV."""
    if not output.read_bytes().endswith(b"\n"):
        raise ValueError("CSV missing final newline or incomplete final row")
    done = 0
    with output.open(newline="") as stream:
        reader = csv.DictReader(stream)
        for i, row in enumerate(reader):
            if i >= len(trials) or None in row or None in row.values() or not row.get("plan_total_ms"):
                raise ValueError(f"Unexpected or incomplete trial at row {i+1}")
            case, series, options = trials[i]
            _, _, settings = prepare_trial(case, **options)
            for key, value in {"series": series, **settings}.items():
                if row.get(key) != ("" if value is None else str(value)):
                    raise ValueError(f"Trial {i+1} differs in {key}, cannot resume")
            done += 1
        return done, reader.fieldnames


def execute(trials, output, overwrite=False, resume=False):
    """Flush each completed trial. Never convert exceptions into planner failures."""
    summary = output.with_name(output.stem + "_summary.csv")
    done, fields = 0, None
    if resume:
        done, fields = completed_prefix(trials, output)
        if not fields:
            raise ValueError("Missing CSV header")
        print(f"Verified {done} completed trials")
    elif not overwrite and (output.exists() or summary.exists()):
        raise FileExistsError("Choose a fresh --output path or pass --overwrite")
    output.parent.mkdir(exist_ok=True, parents=True)
    start = time.perf_counter()
    with output.open("a" if resume else "w", newline="") as stream:
        for i, (case, series, options) in enumerate(trials[done:], done+1):
            row = {"series": series, **run_trial(case, **options)}
            if i == done+1:
                if fields and set(fields) != set(row):
                    raise ValueError("Different CSV schema")
                writer = csv.DictWriter(stream, fieldnames=fields or row)
                if not fields:
                    writer.writeheader()
            writer.writerow(row)
            stream.flush()
            print(f"{i}/{len(trials)} {case.name} seed {case.seed} {series} "
                  f"{row['outcome']} after {row['elapsed_s']:.1f} s", flush=True)
    with output.open(newline="") as stream:
        totals = list(summarize(csv.DictReader(stream)))
    with summary.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=totals[0])
        writer.writeheader()
        writer.writerows(totals)
    print(f"Saved {output} and {summary} in {time.perf_counter()-start:.1f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--experiment", choices=["E1", "E2", "E3", "E4", "E5", "all"], default="E1",
                        help="all combines E1-E4 and reuses default MPPI trials")
    parser.add_argument("--scenarios", choices=SCENARIOS, nargs="+", default=list(SCENARIOS))
    parser.add_argument("--seeds", nargs="+", type=int, default=[0])
    parser.add_argument("--speeds", nargs="+", type=float, default=[0.30, 0.50])
    parser.add_argument("--margins", nargs="+", type=float, default=[0., C.SAFETY_MARGIN, 0.30])
    parser.add_argument("--counts", nargs="+", type=int, default=[125, C.K, 1000])
    parser.add_argument("--horizons", nargs="+", type=int, default=[12, C.N, 35])
    parser.add_argument("--output", type=Path, default=Path("results/trials.csv"))
    parser.add_argument("--dry-run", action="store_true", help="count scheduled trials without running")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--overwrite", action="store_true")
    mode.add_argument("--resume", action="store_true", help="check and continue an interrupted CSV")
    args = parser.parse_args()
    if any(v < 1 for v in args.counts + args.horizons) or any(
            v < 0 or not np.isfinite(v) for v in args.margins):
        parser.error("Use positive sample/horizon counts and finite nonnegative margins")
    trials = list(design(args.experiment, args.scenarios, args.seeds, args.speeds,
                         args.margins, args.counts, args.horizons))
    if not trials:
        parser.error("Include pedestrian cases for E3-E5")
    print(f"{len(trials)} trials scheduled", dict(Counter(series for _, series, _ in trials)), flush=True)
    if not args.dry_run:
        execute(trials, args.output, args.overwrite, args.resume)


if __name__ == "__main__":
    main()
