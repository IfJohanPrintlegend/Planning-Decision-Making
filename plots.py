"""Plots voor het rapport (matplotlib), naar figures/ als PDF en PNG.

    python plots.py                  # baan van de laatste run (last_run.npy)
    python plots.py --samples        # MPPI-samples en voorspelde/echte voetganger op één moment
    python plots.py --experiments    # grafieken van results/*.csv
"""
import argparse
import os
import numpy as np
import matplotlib
matplotlib.use("Agg" if not os.environ.get("DISPLAY") else matplotlib.get_backend())
import matplotlib.pyplot as plt                                     # noqa: E402
from matplotlib.patches import Circle, Polygon, Rectangle           # noqa: E402
import config as C                                                  # noqa: E402
from reference_path import ReferencePath                            # noqa: E402
from run_experiments import DYNAMIC, group, load, wilson            # noqa: E402

BLUE, ORANGE, AQUA, INK, MUTED, GRID = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#e7e7e7"
plt.rcParams.update({"font.size": 8, "axes.edgecolor": "#c2c2c2", "axes.labelcolor": MUTED,
                     "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False, "axes.titlesize": 8,
                     "axes.titlelocation": "left", "lines.linewidth": 2, "pdf.fonttype": 42})


def save(fig, name):
    os.makedirs("figures", exist_ok=True)
    for ext in ("pdf", "png"):
        fig.savefig(f"figures/{name}.{ext}", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(f"-> figures/{name}.pdf / .png")


def draw_garage(ax):
    G = C.GARAGE_SIZE
    ax.add_patch(Rectangle((0, 0), G, G, fill=False, lw=2, ec=INK))
    for (x0, y0, x1, y1) in C.WALLS:
        ax.plot([x0, x1], [y0, y1], "-", color=INK, lw=3, solid_capstyle="butt")
    for q in C.PILLARS:
        ax.add_patch(Circle(q, C.PILLAR_RADIUS, color="#4d3366"))
    ax.add_patch(Circle(C.GOAL, C.GOAL_TOL, color="#0aac23", alpha=0.35, lw=0))
    path = ReferencePath().xy
    ax.plot(path[:, 0], path[:, 1], ":", color=MUTED, lw=1.2, label="Reference path")
    ax.set(aspect="equal", xlabel="x [m]", ylabel="y [m]", xlim=(-0.1, G + 0.1), ylim=(-0.1, G + 0.1))


def draw_car(ax, state, **kw):
    c, s = np.cos(state[2]), np.sin(state[2])
    w = C.CAR_HALF_WIDTH
    box = np.array([(C.CAR_REAR, -w), (C.CAR_FRONT, -w), (C.CAR_FRONT, w), (C.CAR_REAR, w)])
    ax.add_patch(Polygon(box @ np.array([[c, s], [-s, c]]) + state[:2], **kw))


def plot_last_run():
    log = np.load("last_run.npy")               # kolommen: zie simulate.LOG_COLUMNS
    fig, ax = plt.subplots(figsize=(3.5, 3.5))
    draw_garage(ax)
    ax.plot(log[:, 1], log[:, 2], "-", color=BLUE, label="Car (executed)")
    if np.isfinite(log[:, 5]).any():
        ax.plot(log[:, 5], log[:, 6], "-", color=ORANGE, label="Pedestrian")
    for row in log[::20]:
        draw_car(ax, row[1:4], fill=False, ec=BLUE, lw=0.8)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=3)
    save(fig, "trajectory")


def plot_samples(behaviour="S3", seed=0, speed=0.5):
    """Momentopname kort na de gedragsverandering: rollouts, plan en voorspelling."""
    from mppi import MPPI
    from pedestrian import Pedestrian, make_scenario
    from simulate import run
    sc, shot = make_scenario(behaviour, seed, speed), {}

    def grab(env, planner, x, ped_pos, prediction, t):
        # laatste planstap vóór de verandering: hier wijkt de voorspelling het meest af
        if t <= sc.t_switch:
            shot.update(X=planner.last["samples"], w=planner.last["weights"], plan=planner.last["plan"],
                        state=x, ped=ped_pos, pred=prediction, k=int(round(t / C.DT)))
    run(sc, MPPI(seed=50000 + seed), on_step=grab)
    true = Pedestrian(sc)
    true._i = shot["k"]
    future = true.true_future(C.N)
    fig, ax = plt.subplots(figsize=(3.5, 3.3))
    draw_garage(ax)
    show = np.random.default_rng(0).choice(len(shot["X"]), 150, replace=False)
    for i in show:
        ax.plot(*shot["X"][i, :, :2].T, "-", color="#b0b0b0", lw=0.4, alpha=0.5, zorder=1,
                label="Sampled rollouts" if i == show[0] else None)
    ax.plot(*shot["plan"][:, :2].T, "-", color=BLUE, label="MPPI plan")
    ax.plot(*shot["pred"].T, "--", color=ORANGE, label="Predicted pedestrian")
    ax.plot(*future.T, "-", color=AQUA, label="True pedestrian")
    ax.add_patch(Circle(shot["ped"], C.PED_RADIUS, fc="none", ec=INK, lw=1))
    draw_car(ax, shot["state"], fc=BLUE, alpha=0.35, lw=0)
    mid = (shot["state"][:2] + shot["ped"]) / 2
    ax.set(xlim=(mid[0] - 1.7, mid[0] + 1.7), ylim=(mid[1] - 1.5, mid[1] + 1.7))
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.16), ncol=2)
    save(fig, "mppi_samples")


def rate(ax, x, rows, colour, key="collision_ped", **kw):
    """Percentage met 95%-Wilson-interval op x."""
    k, n = sum(r[key] for r in rows), len(rows)
    lo, hi = wilson(k, n)
    ax.errorbar(x, 100 * k / n, [[100 * (k / n - lo)], [100 * (hi - k / n)]], fmt="o", ms=5,
                color=colour, elinewidth=1.2, capsize=0, **kw)


def finish(ax, **kw):
    ax.grid(axis="y", color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.set(**kw)


def plot_e1():
    data = group(load("E1"), "noise", "planner", "behaviour")
    fig, axes = plt.subplots(1, 2, figsize=(7.1, 2.3), sharey=True)
    for ax, noise, title in zip(axes, (0.0, 1.0), ("Exact observations", "Noisy observations")):
        for off, planner, colour in ((-0.13, "mppi", BLUE), (0.13, "dwa", ORANGE)):
            for i, b in enumerate(DYNAMIC):
                rate(ax, i + off, data[noise, planner, b], colour, label=planner.upper() if i == 0 else None)
        finish(ax, title=title, ylim=(-1.5, 45), xticks=range(5),
               xticklabels=["S1\ncontinue", "S2\nstop", "S3\nreverse", "S4\naccelerate", "S5\nhesitate"])
    axes[0].set_ylabel("Pedestrian collisions [%]")
    axes[1].legend(loc="upper left")
    save(fig, "e1_mppi_vs_dwa")


def median_iqr(ax, xs, groups, key, colour, scale=1.0):
    q = np.array([np.nanpercentile([r[key] * scale for r in g], [25, 50, 75]) for g in groups])
    ax.fill_between(xs, q[:, 0], q[:, 2], color=colour, alpha=0.15, lw=0)
    ax.plot(xs, q[:, 1], "o-", ms=4, color=colour)


def plot_e3():
    data = group(load("E3"), "d_safe")
    xs = [k[0] for k in data]
    fig, axes = plt.subplots(1, 3, figsize=(7.1, 2.1), layout="constrained")
    for x, g in zip(xs, data.values()):
        rate(axes[0], x, g, BLUE)
    median_iqr(axes[1], xs, data.values(), "min_ped_clearance", BLUE)
    median_iqr(axes[2], xs, data.values(), "travel_time", BLUE)
    for ax, title in zip(axes, ("Pedestrian collisions [%]", "Minimum clearance [m]", "Travel time, successful runs [s]")):
        finish(ax, title=title, xlabel=r"Safety margin $d_{safe}$ [m]", xticks=xs)
    axes[0].set_ylim(-0.6, None)
    save(fig, "e3_safety_margin")


def plot_e4():
    data, timing = load("E4"), [r for r in load("TIMING") if r["planner"] == "mppi"]
    fig, axes = plt.subplots(2, 2, figsize=(3.5, 3.4), layout="constrained", sharex="col")
    for col, (vary, fixed, val, label) in enumerate((("K", "N", C.N, "Samples K"), ("N", "K", C.K, "Horizon N"))):
        g = group([r for r in data if r[fixed] == val], vary)
        g = dict(sorted(g.items(), key=lambda kv: kv[0][0]))
        xs = [k[0] for k in g]
        for i, rows in enumerate(g.values()):
            rate(axes[0, col], i, rows, BLUE)
        t = group([r for r in timing if r[fixed] == val], vary)
        median_iqr(axes[1, col], range(len(xs)), [t[(x,)] for x in xs], "plan_ms_mean", BLUE)
        finish(axes[0, col], ylim=(-0.6, 18))
        finish(axes[1, col], ylim=(0, None), xlabel=label, xticks=range(len(xs)), xticklabels=[int(x) for x in xs])
    axes[0, 0].set_ylabel("Collisions [%]")
    axes[1, 0].set_ylabel("Planning time [ms]")
    save(fig, "e4_sensitivity")


def plot_e5():
    data = group(load("E5"), "d_safe", "planner")
    fig, ax = plt.subplots(figsize=(3.5, 2.1))
    margins = sorted({k[0] for k in data})
    for off, planner, colour, label in ((-0.08, "mppi", BLUE, "Constant velocity"), (0.08, "mppi_oracle", AQUA, "Oracle")):
        for i, d in enumerate(margins):
            rate(ax, i + off, data[d, planner], colour, label=label if i == 0 else None)
    finish(ax, ylim=(-0.6, 17), xlim=(-0.5, len(margins) - 0.5), xticks=range(len(margins)), xticklabels=margins,
           xlabel=r"Safety margin $d_{safe}$ [m]", ylabel="Pedestrian collisions [%]")
    ax.legend(loc="upper right")
    save(fig, "e5_oracle")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--samples", action="store_true")
    ap.add_argument("--experiments", action="store_true")
    args = ap.parse_args()
    if args.samples:
        plot_samples()
    elif args.experiments:
        for make in (plot_e1, plot_e3, plot_e4, plot_e5):
            make()
    else:
        plot_last_run()
