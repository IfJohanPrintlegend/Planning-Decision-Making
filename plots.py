"""Generate print and screen figures from a single run or a trial CSV."""
import argparse
import csv
from pathlib import Path
import warnings

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np

import config as C


BLUE, ORANGE, TEAL, GREY = "#175794", "#bb4512", "#187767", "#66717d"


def save(fig, output, name):
    for suffix in ("pdf", "png"):
        fig.savefig(output / f"{name}.{suffix}", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {output / name}.pdf and .png")


def trajectory(log, output):
    """Plot the actual route against the original hand-defined centreline."""
    fig, ax = plt.subplots(figsize=(3.5, 3.8), layout="constrained")
    ax.add_patch(Rectangle((0, 0), C.GARAGE_SIZE, C.GARAGE_SIZE, fill=False, lw=1.5))
    for left, right, bottom, top in C.WALL_BOXES:
        ax.add_patch(Rectangle((left, bottom), right-left, top-bottom, color="#414952"))
    for point in C.PILLARS:
        ax.add_patch(Circle(point, C.PILLAR_RADIUS, color="#58456f"))
    ax.add_patch(Circle(C.GOAL, C.GOAL_TOL, color=TEAL, alpha=0.25))
    ax.plot(*C.REF_WAYPOINTS.T, "--", color=GREY, lw=1, label="Reference")
    ax.plot(log[:, 1], log[:, 2], color=BLUE, lw=1.6, label="Car")
    if np.isfinite(log[:, 5]).any():
        ax.plot(log[:, 5], log[:, 6], "-.", color=ORANGE, lw=1.4, label="Pedestrian")
    for label, point in [("A", C.START[:2]), ("B", C.GOAL)]:
        ax.text(*point, label, ha="center", va="center", weight="bold",
                bbox=dict(facecolor="white", alpha=0.8, edgecolor="none", pad=0.7))
    ax.set(aspect="equal", xlabel="x [m]", ylabel="y [m]")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=3, columnspacing=1.1)
    save(fig, output, "trajectory")


def forecast(log, plan, output):
    i = int(plan["index"])
    future, prediction = plan["trajectory"], plan["prediction"]
    measured = log[i:i + len(future) + 1]
    fig, axes = plt.subplots(1, 2 if prediction.size else 1, squeeze=False,
                             figsize=(7 if prediction.size else 3.5, 2.8), layout="constrained")
    ax = axes[0, 0]
    for k, sample in enumerate(plan["samples"]):
        ax.plot(*np.vstack([log[i, 1:3], sample[:, :2]]).T, lw=0.75, color="#b4c6d6",
                label="Samples" if k == 0 else None)
    ax.plot(*measured[:, 1:3].T, color=BLUE, lw=1.8, label="Executed")
    ax.plot(*np.vstack([log[i, 1:3], future[:, :2]]).T, "--", color="black", label="Plan")
    ax.set(aspect="equal", adjustable="datalim", xlabel="x [m]", ylabel="y [m]",
           title=f"Car at {log[i, 0]:.1f} s")
    if prediction.size:
        ax = axes[0, 1]
        # Along-track displacement retains direction during a reversal.
        origin = log[i, 5:7]
        observed = (measured[:, 5:7] - origin) @ C.PED_DIRECTION
        predicted = (prediction - origin) @ C.PED_DIRECTION
        ax.plot(measured[:, 0] - log[i, 0], observed, color=ORANGE, lw=1.8, label="Observed")
        ax.plot(np.arange(len(predicted) + 1) * C.DT, np.r_[0, predicted], "--",
                color="black", label="Predicted")
        ax.set(xlabel="Time since forecast [s]", ylabel="Displacement along crossing [m]",
               title=f"Pedestrian at {log[i, 0]:.1f} s")
    for ax in axes.flat:
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=3, columnspacing=1)
    save(fig, output, "forecast")


def matched_groups(rows, group_by, pair_by):
    """Return one row per common case, in the same order within each treatment."""
    groups = {}
    for row in rows:
        key = tuple(row[name] for name in pair_by)
        group = groups.setdefault(group_by(row), {})
        if key in group:
            raise ValueError(f"Duplicate trial for {group_by(row)} and {key}")
        group[key] = row
    if not groups:
        return {}
    shared = sorted(set.intersection(*(set(g) for g in groups.values())))
    if any(len(group) != len(shared) for group in groups.values()):
        warnings.warn(f"Unequal case sets. Plotting {len(shared)} matched cases per group. "
                      "For completed runs, *_summary.csv includes all available trials.",
                      stacklevel=2)
    return {label: [groups[label][key] for key in shared] for label in sorted(groups)}


def outcomes(ax, groups, x):
    bottom = np.zeros(len(groups))
    width = np.min(np.diff(x)) * 0.56
    for field, color in [("success", TEAL), ("collision", ORANGE), ("timeout", GREY)]:
        rates = [100 * np.mean([int(r[field]) for r in rows]) for rows in groups.values()]
        ax.bar(x, rates, bottom=bottom, color=color, label=field.capitalize(), width=width)
        bottom += rates
    ax.set(ylim=(0, 100), ylabel="Trials [%]")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=3, columnspacing=1,
              handlelength=1, handletextpad=0.4)


def comparison(rows, series, variable, xlabel, name, output):
    selected = [r for r in rows if r["series"] in ("mppi", series)]
    if not any(r["series"] == series for r in selected):
        return
    if variable:
        selected = [r for r in selected if r["scenario"] != "S0"]

    def group_by(row):
        if variable:
            return float(row[variable])
        if series == "oracle":
            return "Constant velocity" if row["series"] == "mppi" else "Oracle"
        return "MPPI" if row["series"] == "mppi" else "Grid"

    groups = matched_groups(selected, group_by, ("scenario", "seed", "speed_nominal_m_s"))
    if len(groups) < 2 or not all(groups.values()):
        print(f"Skipping {name}, no matched comparison")
        return
    joint_success = [all(int(r["success"]) for r in case) for case in zip(*groups.values())]
    n = len(joint_success)
    n_ped = sum(r["scenario"] != "S0" for r in next(iter(groups.values())))
    x = list(groups) if variable else list(range(len(groups)))
    fig, axes = plt.subplots(2, 2, figsize=(7, 4.1), layout="constrained")
    outcomes(axes[0, 0], groups, x)
    axes[0, 0].set_ylabel(f"Trials [%]   (n = {n})")
    fourth = ("plan_mean_ms", "Mean planning time [ms/step]")
    if series == "margin":
        limit = float(selected[0]["eval_gap_m"])
        fourth = ("violation", f"Trials with clearance below {limit:g} m [%]")
    for ax, field, title in [
        (axes[0, 1], "min_clearance_m", f"Mean minimum clearance [m]   (n = {n_ped})"),
        (axes[1, 0], "travel_s", f"Mean travel time [s] · joint successes (n = {sum(joint_success)})"),
        (axes[1, 1], *fourth),
    ]:
        values = []
        for group in groups.values():
            data = [float(r[field]) for r, ok in zip(group, joint_success)
                    if r[field] != "" and (field != "travel_s" or ok)]
            values.append(np.mean(data) if data else np.nan)
        if field == "violation":
            values = 100 * np.asarray(values)
            ax.set(ylim=(-5, 105), yticks=[0, 25, 50, 75, 100])
        if np.isfinite(values).any():
            ax.plot(x, values, "o-" if variable else "o", color=BLUE, ms=5)
            ax.ticklabel_format(axis="y", useOffset=False)
        else:
            ax.text(0.5, 0.5, "No eligible trials", ha="center", transform=ax.transAxes)
            ax.set_yticks([])
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.25)
    pad = 0.55 * np.min(np.diff(x))
    for ax in axes.flat:
        ax.set_xticks(x, [f"{k:g}" if variable else k for k in groups])
        ax.set_xlim(x[0] - pad, x[-1] + pad)
    for ax in axes[1]:
        ax.set_xlabel(xlabel)
    save(fig, output, name)


def experiments(rows, output):
    comparison(rows, "grid", None, "Local planner", "e1_planners", output)
    mppi = [r for r in rows if r["series"] == "mppi"]
    groups = matched_groups([r for r in mppi if r["scenario"] != "S0"],
                            lambda r: r["scenario"], ("seed", "speed_nominal_m_s"))
    # S0 has no speed. Never replicate its observations for different speed levels.
    seeds = {row["seed"] for rows_in_group in groups.values() for row in rows_in_group}
    control = [r for r in mppi if r["scenario"] == "S0" and r["seed"] in seeds]
    if control:
        groups = {"S0": control, **groups}
    if len(groups) >= 2 and all(groups.values()):
        fig, (ax, gaps) = plt.subplots(1, 2, figsize=(7, 2.5), layout="constrained")
        outcomes(ax, groups, range(len(groups)))
        ax.set_xticks(range(len(groups)), [f"{k}\nn={len(v)}" for k, v in groups.items()])
        ax.set_xlabel("Pedestrian scenario")
        for scenario, group in groups.items():
            if scenario != "S0":
                values = [float(r["min_clearance_m"]) for r in group]
                gaps.scatter([scenario] * len(group), values, color=BLUE, alpha=0.6, s=12)
        limit = float(mppi[0]["eval_gap_m"])
        gaps.axhline(limit, color=ORANGE, ls="--", label=f"Evaluation threshold ({limit:g} m)")
        gaps.legend(loc="lower center", bbox_to_anchor=(0.5, 1))
        gaps.set(xlabel="Pedestrian scenario", ylabel="Minimum clearance [m]")
        gaps.margins(x=0.17, y=0.12)
        save(fig, output, "e2_behaviour")
    comparison(rows, "margin", "margin_m", "Safety margin [m]", "e3_margin", output)
    comparison(rows, "samples", "candidates", "Sample count K", "e4_samples", output)
    comparison(rows, "horizon", "horizon", "Horizon N [steps]", "e4_horizon", output)
    comparison(rows, "oracle", None, "MPPI predictor", "e5_oracle", output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="Plot experiments instead of last_run.npy")
    parser.add_argument("--output", type=Path, default=Path("figures"))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 8, "axes.titlesize": 9, "pdf.fonttype": 42,
                         "legend.frameon": False, "axes.spines.top": False,
                         "axes.spines.right": False})
    if args.csv:
        with args.csv.open(newline="") as stream:
            experiments(list(csv.DictReader(stream)), args.output)
    else:
        log = np.load("last_run.npy")
        trajectory(log, args.output)
        if Path("last_plan.npz").exists():
            with np.load("last_plan.npz") as plan:
                forecast(log, plan, args.output)


if __name__ == "__main__":
    main()
