"""
analyze_e3.py -- ANALYSE VAN HET VERVOLGEXPERIMENT
==================================================
Leest <map>/e3/runs.csv en schrijft <map>/tables/ en <map>/figures/. Opzet en hoofdtoets liggen vast in
docs/vervolgexperiment_e3.md. Wordt aangeroepen door run_all.py; los draaien kan ook:

    python analyze_e3.py                          # results/vervolg
    python analyze_e3.py results/quick/vervolg    # de rooktest
"""
import os
import sys
import config as C
import numpy as np
from analyze import PLANNERS, WIDTH, load, outcomes, pairs, percentage, plt, save, select, write_table
from statistics_tools import mcnemar_exact, wilson

LABELS = {"x1": "x1 (predictable)", "x2": "x2", "x3": "x3", "reverse": "reverse"}
PRIMARY = ("x2", 0.0)


def compare(rows, behaviour, d):
    """Gepaarde vergelijking van botsingen met voetgangers in één cel, of None zonder paren."""
    pr = pairs(select(rows, param=behaviour, d_safe=d), "S3", "mppi_cv", "mppi_oracle")
    if not pr:
        return None
    n, hits = len(pr), [(int(x["collision_ped"]), int(y["collision_ped"])) for x, y in pr]
    moving = [(int(x["collision_ped"] and not x["hit_passive"]), int(y["collision_ped"] and not y["hit_passive"])) for x, y in pr]
    only = lambda h: (sum(a > b for a, b in h), sum(a < b for a, b in h))                     # noqa: E731
    b, c = only(hits)
    return {"Behaviour": LABELS[behaviour], "d_safe [m]": f"{d:g}", "pairs": n,
            "MPPI-CV coll. ped. [%]": percentage(sum(a for a, _ in hits), n), "Oracle coll. ped. [%]": percentage(sum(y for _, y in hits), n),
            "Difference [pp]": round(100 * (b - c) / n, 2), "only MPPI-CV collides": b, "only oracle collides": c,
            "McNemar p": f"{mcnemar_exact(b, c):.3g}",
            "MPPI-CV passive": sum(a for a, _ in hits) - sum(a for a, _ in moving),
            "Oracle passive": sum(y for _, y in hits) - sum(y for _, y in moving),
            "McNemar p, without passive": f"{mcnemar_exact(*only(moving)):.3g}"}


def figure(rows, out):
    fig, axes = plt.subplots(1, len(C.E3_D_SAFE), figsize=(1.45 * WIDTH, 2.1), sharey=True, squeeze=False)
    for ax, d in zip(axes[0], C.E3_D_SAFE):
        for i, pl in enumerate(("mppi_cv", "mppi_oracle")):
            for j, b in enumerate(C.E3_BEHAVIOURS):
                g = select(rows, param=b, d_safe=d, planner=pl)
                if g:
                    k, n = sum(r["collision_ped"] for r in g), len(g)
                    passive, (lo, hi) = np.nansum([r["hit_passive"] for r in g]), wilson(k, n)
                    x, colour = j + 0.36 * (i - 0.5), PLANNERS[pl][1]
                    ax.bar(x, 100 * k / n, 0.33, color=colour, label=PLANNERS[pl][0] if j == 0 else None)
                    ax.bar(x, 100 * passive / n, 0.33, bottom=100 * (k - passive) / n, color="white", alpha=0.55, lw=0)
                    ax.errorbar(x, 100 * k / n, [[100 * max(0, k / n - lo)], [100 * max(0, hi - k / n)]], color="#191919", lw=0.8, capsize=2)
        ax.set(xticks=range(len(C.E3_BEHAVIOURS)), xticklabels=C.E3_BEHAVIOURS)
        ax.axvline(len(C.E3_BEHAVIOURS) - 1.5, color="#a0a0a0", lw=0.7, ls=":")      # omkeren is een andere soort
        ax.set_title(f"$d_{{safe}}$ = {d:g} m", fontsize=8)
        ax.grid(axis="x", visible=False)
    axes[0][0].set_ylabel("Pedestrian collisions [%]")
    axes[0][0].set_ylim(0, None)
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, ncol=2, loc="lower center", bbox_to_anchor=(0.5, 0.98))
    fig.text(0.5, -0.06, "light part of a bar: car passive at contact", ha="center", fontsize=6.5, color="#666666")
    save(fig, out, "e3_collisions")


def analyze(out):
    rows = load(os.path.join(out, "e3"))
    if not rows:
        print(f"geen resultaten gevonden in {out}/e3")
        return
    primary = compare(rows, *PRIMARY)
    if primary:
        write_table(out, "e3_primary", [primary], "E3, primary test fixed beforehand: pedestrian collisions at x2 and d_safe = 0.")
    cells = [q for d in C.E3_D_SAFE for b in C.E3_BEHAVIOURS if (q := compare(rows, b, d))]
    write_table(out, "e3_collisions", cells, "E3: pedestrian collisions per behaviour and safety margin, equal seeds. "
                "Only x2 at d_safe = 0 is confirmatory; the other p-values are exploratory and uncorrected.")
    table = []
    for d in C.E3_D_SAFE:
        for b in C.E3_BEHAVIOURS:
            for pl in ("mppi_cv", "mppi_oracle"):
                g = select(rows, param=b, d_safe=d, planner=pl)
                if g:
                    table.append({"d_safe [m]": f"{d:g}", "Behaviour": LABELS[b], "Planner": PLANNERS[pl][0], **outcomes(g),
                                  "encounters per run": round(np.mean([r["encounters"] for r in g]), 2),
                                  "met after change per run": round(np.mean([r["met_after_change"] for r in g]), 2),
                                  "runs with a meeting after change [%]": round(100 * np.mean([r["met_after_change"] > 0 for r in g]), 1)})
    write_table(out, "e3_overview", table, "E3: all metrics per cell.")
    figure(rows, out)
    print(f"tabellen -> {out}/tables/   figuur -> {out}/figures/")
    if primary:
        print(f"hoofdtoets (x2, d_safe = 0, {primary['pairs']} paren): alleen MPPI-CV botst {primary['only MPPI-CV collides']}x, "
              f"alleen oracle {primary['only oracle collides']}x, p = {primary['McNemar p']}")


if __name__ == "__main__":
    analyze(sys.argv[1] if len(sys.argv) > 1 else os.path.join("results", "vervolg"))
