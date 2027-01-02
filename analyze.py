"""
analyze.py -- TABELLEN EN FIGUREN
=================================
Leest results/{e1,e2,timing}/runs.csv en schrijft naar results/tables/ (CSV en LaTeX) en
results/figures/ (PDF). Wordt aangeroepen door run_all.py; los draaien kan ook:

    python analyze.py                 # results/
    python analyze.py results/quick   # de rooktest

Engelse labels, want de figuren zijn voor het verslag. Uitleg per bestand: docs/resultaten_formaat.md.
"""
import csv
import glob
import os
import sys
import config as C
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt                                     # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle           # noqa: E402
from statistics_tools import bootstrap_median, mcnemar_exact, wilson   # noqa: E402

INK, MUTED, GREY = "#191919", "#666666", "#e7e7e7"
PLANNERS = {"mppi_cv": ("MPPI-CV", "#257de0"), "mppi_oracle": ("MPPI-oracle", "#00a383"), "dwa_cv": ("DWA-CV", "#f47230")}
SCENARIOS = ("S0", "S1", "S2", "S3")
PARAMS = {"d_safe": ("Safety margin $d_{safe}$ [m]", "d_safe", C.D_SAFE), "lam": (r"Temperature $\lambda$ [-]", "lam", C.LAMBDA),
          "N": ("Horizon $N$ [steps]", "N", C.N), "K": ("Samples $K$ [-]", "K", C.K)}
WIDTH = 3.45                                                        # [inch] één IEEE-kolom
plt.rcParams.update({"font.size": 8, "axes.edgecolor": "#a0a0a0", "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": GREY, "grid.linewidth": 0.6, "axes.axisbelow": True,
                     "legend.frameon": False, "legend.fontsize": 7, "lines.linewidth": 1.5, "pdf.fonttype": 42})


# ---------------------------------------------------------------------------- lezen en schrijven
def load(folder):
    path = os.path.join(folder, "runs.csv")
    if not os.path.exists(path):
        return []

    def convert(x):
        try:
            return float(x)
        except ValueError:
            return np.nan if x == "" else x
    with open(path, newline="") as f:
        return [{k: convert(v) for k, v in r.items()} for r in csv.DictReader(f)]


def select(rows, **conditions):
    return [r for r in rows if all(r[k] == v for k, v in conditions.items())]


def column(rows, key):
    v = np.array([r[key] for r in rows], float)
    return v[np.isfinite(v)]


def write_table(out, name, rows, caption):
    """Schrijf een lijst dicts als CSV en als LaTeX-tabel (booktabs)."""
    if not rows:
        return
    os.makedirs(os.path.join(out, "tables"), exist_ok=True)
    base = os.path.join(out, "tables", name)
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, rows[0])
        w.writeheader()
        w.writerows(rows)
    escape = lambda x: str(x).replace("%", r"\%").replace("_", r"\_").replace("±", r"$\pm$")      # noqa: E731
    with open(base + ".tex", "w") as f:
        f.write("\\begin{table*}[t]\n\\centering\n\\caption{" + escape(caption) + "}\n\\label{tab:" + name + "}\n")
        f.write("\\begin{tabular}{" + "l" * len(rows[0]) + "}\n\\toprule\n")
        f.write(" & ".join(map(escape, rows[0])) + " \\\\\n\\midrule\n")
        f.writelines(" & ".join(map(escape, r.values())) + " \\\\\n" for r in rows)
        f.write("\\bottomrule\n\\end{tabular}\n\\end{table*}\n")


def save(fig, out, name):
    os.makedirs(os.path.join(out, "figures"), exist_ok=True)
    fig.savefig(os.path.join(out, "figures", name + ".pdf"), bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


def percentage(k, n):
    lo, hi = wilson(k, n)
    return f"{100 * k / n:.0f} ({100 * lo:.0f}-{100 * hi:.0f})" if n else "-"


def median_iqr(values, digits=2):
    if len(values) == 0:
        return "-"
    q = np.percentile(values, [50, 25, 75])
    return f"{q[0]:.{digits}f} ({q[1]:.{digits}f}-{q[2]:.{digits}f})"


def outcomes(rows):
    n, count = len(rows), lambda key: int(sum(r[key] for r in rows))
    return {"n": n, "Success [%]": percentage(count("success"), n), "Coll. ped. [%]": percentage(count("collision_ped"), n),
            "of which passive": int(np.nansum([r["hit_passive"] for r in rows])),
            "Coll. static [%]": percentage(count("collision_static"), n), "Timeout [%]": percentage(count("timeout"), n),
            "d_min [m]": median_iqr(column(rows, "d_min")), "t_f [s]": median_iqr(column(rows, "travel_time"), 1),
            "Plan mean [ms]": median_iqr(column(rows, "plan_ms_mean"), 1),
            "Plan p95 [ms]": median_iqr(column(rows, "plan_ms_p95"), 1)}


def pairs(rows, scenario, first, second):
    """[(run van first, run van second)] met dezelfde seed."""
    b = {r["seed"]: r for r in select(rows, scenario=scenario, planner=second)}
    return [(r, b[r["seed"]]) for r in select(rows, scenario=scenario, planner=first) if r["seed"] in b]


# ---------------------------------------------------------------------------- E1
def collision_cause(run, oracle):
    """Indeling van een botsing van MPPI-CV met een voetganger (docs/technische_notities.md §9)."""
    return "planner or scenario" if oracle["collision_ped"] else "prediction"


def analyze_e1(rows, out):
    table = [dict(Scenario=sc, Planner=PLANNERS[pl][0], **outcomes(g)) for sc in SCENARIOS for pl in PLANNERS
             if (g := select(rows, scenario=sc, planner=pl))]
    write_table(out, "e1_overview", table, "E1: results per scenario and planner. Percentages with 95% Wilson interval, "
                "continuous metrics as median (IQR). t_f over successful runs only.")
    worlds = [r for sc in SCENARIOS for r in [select(rows, scenario=sc, planner="mppi_cv")] if r]
    write_table(out, "worlds", [dict(Scenario=g[0]["scenario"], n=len(g), **{
        "RRT* length [m]": median_iqr(column(g, "rrt_length")), "Reference path [m]": median_iqr(column(g, "path_length")),
        "RRT* time [s]": median_iqr(column(g, "rrt_time")), "Redrawn environments": int(sum(r["redraws"] for r in g)),
        "Seeds with redraw": sum(r["redraws"] > 0 for r in g)}) for g in worlds], "Generated environments.")

    paired, gaps, causes = [], [], []
    for sc in SCENARIOS:
        for other in ("dwa_cv", "mppi_oracle"):
            pr = pairs(rows, sc, "mppi_cv", other)
            if not pr:
                continue
            b = sum(x["success"] > y["success"] for x, y in pr)
            c = sum(x["success"] < y["success"] for x, y in pr)
            dm = bootstrap_median([x["d_min"] - y["d_min"] for x, y in pr])
            both = [(x, y) for x, y in pr if x["success"] and y["success"]]
            tf = bootstrap_median([x["travel_time"] - y["travel_time"] for x, y in both])
            show = lambda q: "-" if np.isnan(q[0]) else f"{q[0]:.2f} ({q[1]:.2f} to {q[2]:.2f})"     # noqa: E731
            paired.append({"Scenario": sc, "MPPI-CV vs": PLANNERS[other][0], "pairs": len(pr), "only MPPI-CV succeeds": b,
                           "only other succeeds": c, "McNemar p": f"{mcnemar_exact(b, c):.4f}", "d_min difference [m]": show(dm),
                           "pairs both succeed": len(both), "t_f difference [s]": show(tf)})
        pr = pairs(rows, sc, "mppi_cv", "mppi_oracle")
        if pr:
            gaps.append({"Scenario": sc, "n": len(pr), "MPPI-CV success [%]": round(100 * np.mean([x["success"] for x, _ in pr]), 1),
                         "Oracle success [%]": round(100 * np.mean([y["success"] for _, y in pr]), 1),
                         "Oracle gap [pp]": round(100 * np.mean([y["success"] - x["success"] for x, y in pr]), 1)})
            hits = [(x, y) for x, y in pr if x["collision_ped"]]
            count = lambda cause, passive: sum(collision_cause(x, y) == cause and bool(x["hit_passive"]) == passive  # noqa: E731
                                               for x, y in hits)
            causes.append({"Scenario": sc, "MPPI-CV collisions": len(hits),
                           "prediction, car moving": count("prediction", False), "prediction, car passive": count("prediction", True),
                           "planner or scenario, car moving": count("planner or scenario", False),
                           "planner or scenario, car passive": count("planner or scenario", True)})
    write_table(out, "e1_paired", paired, "E1: paired comparisons on equal seeds, MPPI-CV minus the other planner. "
                "Median difference with 95% bootstrap interval.")
    write_table(out, "e1_oracle_gap", gaps, "Oracle gap per scenario in percentage points.")
    write_table(out, "e1_collision_causes", causes, "MPPI-CV collisions with pedestrians. Prediction: the oracle avoids a "
                "pedestrian collision on the same seed. Passive: car (almost) at rest at contact.")
    hits = [r for r in select(rows, scenario="S3") if r["collision_ped"]]
    write_table(out, "e1_s3_collisions", [{k: r[k] for k in ("planner", "seed", "hit_time", "hit_ped", "hit_speed", "hit_passive",
                "hit_doubled", "hit_since_switch", "hit_switch_to_meet", "hit_dist_at_switch")} for r in hits],
                "All pedestrian collisions in S3.")
    figure_outcomes(rows, out)
    figure_gap(gaps, out)
    figure_causes(causes, out)
    figure_since_doubling(hits, out)
    figure_boxes(rows, out)


def figure_outcomes(rows, out):
    fig, ax = plt.subplots(figsize=(WIDTH, 2.1))
    for i, (pl, (label, colour)) in enumerate(PLANNERS.items()):
        for j, sc in enumerate(SCENARIOS):
            g = select(rows, scenario=sc, planner=pl)
            if g:
                k, n = sum(r["success"] for r in g), len(g)
                lo, hi = wilson(k, n)
                ax.bar(j + 0.27 * (i - 1), 100 * k / n, 0.25, color=colour, label=label if j == 0 else None)
                ax.errorbar(j + 0.27 * (i - 1), 100 * k / n, [[100 * max(0, k / n - lo)], [100 * max(0, hi - k / n)]], color=INK, lw=0.8, capsize=2)
    ax.set(xticks=range(4), xticklabels=SCENARIOS, ylabel="Success rate [%]", ylim=(0, 105))
    ax.grid(axis="x", visible=False)
    ax.legend(ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    save(fig, out, "e1_success")


def figure_gap(gaps, out):
    fig, ax = plt.subplots(figsize=(WIDTH, 1.7))
    values = [g["Oracle gap [pp]"] for g in gaps]
    ax.bar([g["Scenario"] for g in gaps], values, 0.5, color=PLANNERS["mppi_oracle"][1])
    for i, v in enumerate(values):
        ax.annotate(f"{v:+.1f}", (i, v), ha="center", va="bottom" if v >= 0 else "top", fontsize=7)
    ax.axhline(0, color=INK, lw=0.8)
    ax.margins(y=0.2)
    ax.grid(axis="x", visible=False)
    ax.set_ylabel("Oracle gap [pp]")
    save(fig, out, "e1_oracle_gap")


def figure_causes(causes, out):
    causes = [c for c in causes if c["Scenario"] in ("S2", "S3")]
    fig, ax = plt.subplots(figsize=(WIDTH, 1.8))
    colours = ("#257de0", "#a9cdf5", "#6a4ce2", "#cabff5")
    left = np.zeros(len(causes))
    for key, colour in zip(list(causes[0])[2:] if causes else [], colours):
        v = np.array([c[key] for c in causes])
        ax.barh([c["Scenario"] for c in causes], v, 0.5, left=left, color=colour, label=key.capitalize())
        left += v
    ax.set_xlabel("MPPI-CV collisions with pedestrians [runs]")
    ax.xaxis.get_major_locator().set_params(integer=True)
    ax.set_xlim(0, max(1, left.max() if len(left) else 1) * 1.05)
    ax.grid(axis="y", visible=False)
    ax.legend(loc="lower center", bbox_to_anchor=(0.45, 1.0), ncol=2, fontsize=6)
    save(fig, out, "e1_collision_causes")


def figure_since_doubling(hits, out):
    fig, ax = plt.subplots(figsize=(WIDTH, 1.8))
    for i, (pl, (label, colour)) in enumerate(PLANNERS.items()):
        g = [r for r in hits if r["planner"] == pl]
        for passive, face in ((0, colour), (1, "white")):
            t = [r["hit_since_switch"] for r in g if r["hit_passive"] == passive]
            ax.scatter(t, np.full(len(t), i) + np.linspace(-0.2, 0.2, len(t)) if len(t) > 1 else np.full(len(t), i), s=16,
                       facecolor=face, edgecolor=colour)
    ax.axvline(0, color=INK, lw=0.8, ls="--")
    ax.set(yticks=range(3), yticklabels=[v[0] for v in PLANNERS.values()], ylim=(2.5, -0.5),
           xlabel="Time of collision after speed doubling [s]")
    ax.set_title("open marker: car passive at contact", fontsize=7, color=MUTED, loc="left")
    if not hits:
        ax.text(0.5, 0.5, "no collisions", transform=ax.transAxes, ha="center", color=MUTED)
    save(fig, out, "e1_s3_time_after_doubling")


def figure_boxes(rows, out):
    for key, label, scs, name in (("d_min", "$d_{min}$ to pedestrians [m]", ("S2", "S3"), "e1_dmin"),
                                  ("travel_time", "Travel time $t_f$ [s]", SCENARIOS, "e1_travel_time"),
                                  ("plan_ms_mean", "Computation time per step [ms]", SCENARIOS, "e1_computation_time")):
        fig, ax = plt.subplots(figsize=(WIDTH, 2.0))
        for i, (pl, (text, colour)) in enumerate(PLANNERS.items()):
            data = [column(select(rows, scenario=sc, planner=pl), key) for sc in scs]
            box = ax.boxplot(data, positions=np.arange(len(scs)) + 0.27 * (i - 1), widths=0.22, patch_artist=True,
                             flierprops=dict(marker=".", ms=3, mec=colour), medianprops=dict(color=INK, lw=1))
            for patch in box["boxes"]:
                patch.set(facecolor=colour, edgecolor=colour, alpha=0.75)
            ax.plot([], [], "s", color=colour, label=text)
        ax.set(xticks=range(len(scs)), xticklabels=scs, ylabel=label)
        ax.grid(axis="x", visible=False)
        ax.legend(ncol=3, loc="lower center", bbox_to_anchor=(0.5, 1.0))
        save(fig, out, name)


# ---------------------------------------------------------------------------- E2
def analyze_e2(rows, timing, out):
    analyze_e2_oracle(rows, out)
    rows = select(rows, planner="mppi_cv")
    default, table = select(rows, param="default"), []
    timing = [r for r in timing if r["planner"] == "mppi_cv"]
    for name, (label, key, standard) in PARAMS.items():
        groups = {standard: default}
        for r in select(rows, param=name):
            groups.setdefault(r[key], []).append(r)
        groups = dict(sorted((k, g) for k, g in groups.items() if g))
        if not groups:
            continue
        clean = {}                                  # rekentijd: uit --experiment timing als die er is
        for r in timing:
            if r["param"] in (name, "default"):
                clean.setdefault(r[key], []).append(r)
        for value, g in groups.items():
            row = dict(Parameter=name, Value=f"{value:g}", **outcomes(g))
            row["Plan mean, 1 worker [ms]"] = median_iqr(column(clean.get(value, []), "plan_ms_mean"), 1)
            table.append(row)
        figure_parameter(name, label, groups, clean, out)
    write_table(out, "e2_overview", table, "E2: influence of planner parameters, MPPI-CV in S3, one parameter at a time.")


def analyze_e2_oracle(rows, out):
    """MPPI-CV tegen MPPI-oracle bij elke veiligheidsmarge: waar worden voorspelfouten gevaarlijk?"""
    rows = [r for r in rows if r["param"] in ("default", "d_safe")]
    table = []
    for d in sorted({r["d_safe"] for r in rows}):
        pr = pairs(select(rows, d_safe=d), "S3", "mppi_cv", "mppi_oracle")
        if not pr:
            continue
        n = len(pr)
        b = sum(x["success"] > y["success"] for x, y in pr)
        c = sum(x["success"] < y["success"] for x, y in pr)
        hit_cv = sum(x["collision_ped"] > y["collision_ped"] for x, y in pr)
        hit_oracle = sum(x["collision_ped"] < y["collision_ped"] for x, y in pr)
        table.append({"d_safe [m]": f"{d:g}", "pairs": n,
                      "MPPI-CV success [%]": percentage(sum(x["success"] for x, _ in pr), n),
                      "Oracle success [%]": percentage(sum(y["success"] for _, y in pr), n),
                      "Oracle gap [pp]": round(100 * (c - b) / n, 1), "McNemar p (success)": f"{mcnemar_exact(b, c):.4f}",
                      "MPPI-CV coll. ped. [%]": percentage(sum(x["collision_ped"] for x, _ in pr), n),
                      "Oracle coll. ped. [%]": percentage(sum(y["collision_ped"] for _, y in pr), n),
                      "only MPPI-CV collides": hit_cv, "only oracle collides": hit_oracle,
                      "McNemar p (coll. ped.)": f"{mcnemar_exact(hit_cv, hit_oracle):.4f}"})
    write_table(out, "e2_oracle_d_safe", table, "MPPI-CV versus MPPI-oracle in S3 for each safety margin, equal seeds.")
    if not table:
        return
    fig, axes = plt.subplots(2, 1, figsize=(WIDTH, 3.0), sharex=True)
    margins = [float(r["d_safe [m]"]) for r in table]
    for ax, key, text in ((axes[0], "success", "Success [%]"), (axes[1], "collision_ped", "Pedestrian\ncollision [%]")):
        for pl in ("mppi_cv", "mppi_oracle"):
            groups = [select(rows, d_safe=d, planner=pl) for d in margins]
            k, n = [sum(r[key] for r in g) for g in groups], [len(g) for g in groups]
            ci = 100 * np.array([wilson(a, b) for a, b in zip(k, n)])
            ax.plot(margins, 100 * np.array(k) / n, "o-", ms=3.5, color=PLANNERS[pl][1], label=PLANNERS[pl][0])
            ax.fill_between(margins, ci[:, 0], ci[:, 1], color=PLANNERS[pl][1], alpha=0.13, lw=0)
        ax.set(ylabel=text, ylim=(-3, 103) if key == "success" else (0, None))
    axes[0].legend(ncol=2, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    axes[1].set(xlabel=PARAMS["d_safe"][0], xticks=margins)
    fig.align_ylabels(axes)
    save(fig, out, "e2_oracle_d_safe")


def figure_parameter(name, label, groups, clean, out):
    x = np.arange(len(groups))                      # gelijke afstand tussen de geteste waarden
    fig, axes = plt.subplots(4, 1, figsize=(WIDTH, 5.2), sharex=True, height_ratios=[1.4, 1, 1, 1])
    for key, text, colour, marker in (("success", "Success", "#257de0", "o"), ("collision_ped", "Pedestrian collision", "#d43d51", "s"),
                                      ("collision_static", "Static collision", "#7a5c1e", "^"), ("timeout", "Timeout", "#8a8a8a", "v")):
        k = [sum(r[key] for r in g) for g in groups.values()]
        n = [len(g) for g in groups.values()]
        ci = np.array([wilson(a, b) for a, b in zip(k, n)]) * 100
        axes[0].plot(x, 100 * np.array(k) / n, marker=marker, ms=3.5, color=colour, label=text)
        axes[0].fill_between(x, ci[:, 0], ci[:, 1], color=colour, alpha=0.13, lw=0)
    axes[0].set(ylabel="Runs [%]", ylim=(-3, 103))
    axes[0].legend(ncol=2, loc="lower center", bbox_to_anchor=(0.5, 1.0))
    for ax, key, text in ((axes[1], "d_min", "$d_{min}$ [m]"), (axes[2], "travel_time", "$t_f$ [s]")):
        ax.boxplot([column(g, key) for g in groups.values()], positions=x, widths=0.4, patch_artist=True,
                   boxprops=dict(facecolor="#a9cdf5", edgecolor="#257de0"), medianprops=dict(color=INK), flierprops=dict(marker=".", ms=3))
        ax.set_ylabel(text)
    source = clean if all(v in clean for v in groups) else groups
    data = [column(source[v], "plan_ms_mean") for v in groups]
    axes[3].plot(x, [np.median(d) for d in data], "o-", ms=3.5, color="#257de0", label="mean")
    axes[3].plot(x, [np.median(column(source[v], "plan_ms_p95")) for v in groups], "o--", ms=3.5, color="#6a4ce2", label="p95")
    axes[3].axhline(1000 * C.DT, color="#d43d51", lw=0.9, ls=":", label=r"$\Delta t$")
    axes[3].set(ylabel="Time/step [ms]" + ("" if source is clean else "\n(parallel runs)"), xlabel=label, xticks=x,
                xticklabels=[f"{v:g}" for v in groups], yscale="log")
    axes[3].legend(ncol=3, fontsize=6)
    fig.align_ylabels(axes)
    save(fig, out, f"e2_{name}")


def timing_table(rows, out):
    table = []
    for pl in ("mppi_cv", "dwa_cv"):
        groups = {}
        for r in select(rows, planner=pl):
            groups.setdefault((r["K"], r["N"], r["lam"] if pl == "mppi_cv" else "-", r["d_safe"]), []).append(r)
        table += [dict(Planner=PLANNERS[pl][0], K=int(k), N=int(n), **{"lambda": lam, "d_safe [m]": d, "runs": len(g),
                  "mean [ms]": median_iqr(column(g, "plan_ms_mean"), 1), "p95 [ms]": median_iqr(column(g, "plan_ms_p95"), 1)})
                  for (k, n, lam, d), g in sorted(groups.items(), key=str)]
    write_table(out, "timing", table, "Computation time per planner step, measured with one worker.")


# ---------------------------------------------------------------------------- trajectplot
def draw_garage(ax, pillars):
    G = C.GARAGE_SIZE
    ax.add_patch(Rectangle((0, 0), G, G, fill=False, lw=1.5, ec=INK))
    for x0, y0, x1, y1 in C.WALLS:
        h = C.WALL_T / 2
        ax.add_patch(Rectangle((min(x0, x1) - h, min(y0, y1) - h), abs(x1 - x0) + 2 * h, abs(y1 - y0) + 2 * h, color=INK, lw=0))
    for q in pillars:
        ax.add_patch(Circle(q, C.PILLAR_RADIUS, color="#4d3366", lw=0))
    ax.add_patch(Circle(C.GOAL, C.GOAL_TOL, color="#0aac23", alpha=0.35, lw=0))
    ax.set(aspect="equal", xlabel="x [m]", xlim=(-0.1, G + 0.1), ylim=(-0.1, G + 0.1))
    ax.grid(False)


def draw_car(ax, state, **kw):
    c, s = np.cos(state[2]), np.sin(state[2])
    w = C.CAR_HALF_WIDTH
    box = np.array([(C.CAR_REAR, -w), (C.CAR_FRONT, -w), (C.CAR_FRONT, w), (C.CAR_REAR, w)])
    ax.add_patch(Polygon(box @ np.array([[c, s], [-s, c]]) + state[:2], **kw))


def representative_seed(rows):
    """S3-seed waarvan de travel time van MPPI-CV het dichtst bij de mediaan ligt. Zo kiezen we niet
    zelf een mooie run. Zonder geslaagde runs: de laagste seed."""
    g = [r for r in select(rows, scenario="S3", planner="mppi_cv")]
    ok = [r for r in g if r["success"]]
    if not ok:
        return int(min(r["seed"] for r in g)) if g else None
    median = np.median([r["travel_time"] for r in ok])
    return int(min(ok, key=lambda r: (abs(r["travel_time"] - median), r["seed"]))["seed"])


def figure_trajectory(rows, folder, out):
    seed = representative_seed(rows)
    files = [] if seed is None else [(pl, f) for pl in ("mppi_cv", "dwa_cv")
                                     for f in glob.glob(os.path.join(folder, "traj", f"S3_{pl}_default_{seed:04d}.npz"))]
    if not files:
        return
    fig, axes = plt.subplots(1, len(files), figsize=(2 * WIDTH, 3.5), sharey=True, squeeze=False)
    for ax, (pl, f) in zip(axes[0], files):
        log = np.load(f)
        label, colour = PLANNERS[pl]
        draw_garage(ax, log["pillars"])
        ax.plot(*log["path"].T, ":", color=MUTED, lw=1, label="RRT* reference path")
        ax.plot(*log["state"][:, :2].T, color=colour, label=label)
        for k in range(0, len(log["state"]), 25):
            draw_car(ax, log["state"][k], fill=False, ec=colour, lw=0.6)
        for i in range(log["peds"].shape[1]):
            q = log["peds"][:, i]
            ax.plot(*q.T, color="#d43d51", lw=1, label="Pedestrians" if i == 0 else None)
            k = int(np.ceil(log["t_switch"][i] / C.DT))
            if k < len(q):
                ax.plot(*q[k], "*", color="#d43d51", ms=6, label="Speed doubles" if i == 0 else None)
        r = select(rows, scenario="S3", planner=pl, seed=float(seed))[0]
        ax.set_title(f"{label}, seed {seed}: {r['outcome'].replace('_', ' ')}, {r['end_time']:.1f} s", fontsize=8)
    axes[0][0].set_ylabel("y [m]")
    handles = {t: h for ax in axes[0] for h, t in zip(*ax.get_legend_handles_labels())}
    fig.legend(handles.values(), handles.keys(), loc="lower center", ncol=len(handles), bbox_to_anchor=(0.5, -0.05))
    save(fig, out, "s3_trajectories")


def analyze(out="results"):
    e1, e2, timing = (load(os.path.join(out, e)) for e in ("e1", "e2", "timing"))
    if e1:
        analyze_e1(e1, out)
        figure_trajectory(e1, os.path.join(out, "e1"), out)
    if e2:
        analyze_e2(e2, timing, out)
    if timing:
        timing_table(timing, out)
    if not (e1 or e2 or timing):
        print(f"geen resultaten gevonden in {out}")
    else:
        print(f"tabellen -> {out}/tables/   figuren -> {out}/figures/")


if __name__ == "__main__":
    analyze(sys.argv[1] if len(sys.argv) > 1 else "results")
