"""
examples.py -- VOORBEELDRUNS: FIGUREN EN VIDEO'S
================================================
    python examples.py                # alles naar voorbeelden/
    python examples.py --no-video     # alleen de figuren

Speelt runs uit E1 en E2 opnieuw af met dezelfde instellingen en seed. Een run die niet precies
eindigt zoals in runs.csv, stopt het script. Om niet zelf mooie voorbeelden uit te zoeken, ligt de
keuze vast in choose(): steeds de laagste seed die het verschijnsel laat zien.
"""
import argparse
import os
from multiprocessing import get_context
import config as C
import numpy as np
import matplotlib
from PIL import Image, ImageDraw, ImageFont
import run_all
from analyze import INK, MUTED, PLANNERS, WIDTH, draw_car, draw_garage, load, plt, representative_seed, select

SOURCE, OUT = os.path.join(run_all.ROOT, "results"), os.path.join(run_all.ROOT, "voorbeelden")
RED, GREEN = "#d43d51", "#0a8a1e"
FONT = os.path.join(matplotlib.get_data_path(), "fonts", "ttf", "DejaVuSans.ttf")
ENDS = dict(goal="goal reached", timeout="timeout (stuck)", collision_pedestrian="COLLISION with pedestrian",
            collision_static="COLLISION with wall/pillar")


def choose(e1, e2):
    """{naam: [(experiment, rij, bijschrift), ...]}; panelen naast elkaar hebben dezelfde seed."""
    by = lambda rows, **k: {int(r["seed"]): r for r in select(rows, **k)}                     # noqa: E731
    s3 = {p: by(e1, scenario="S3", planner=p) for p in PLANNERS}
    cv = by(e2, planner="mppi_cv", param="default")
    zero = {p: by(e2, planner=p, param="d_safe", d_safe=0.0) for p in ("mppi_cv", "mppi_oracle")}
    lam, short = by(e2, param="lam", lam=C.E2_VALUES["lam"][-1]), by(e2, param="N", N=10.0)
    s1 = by(e1, scenario="S1", planner="mppi_cv")
    first = lambda test: min(s for s in cv if test(s))                                        # noqa: E731

    typical = representative_seed(e1)
    a = first(lambda s: s3["mppi_cv"][s]["success"] and not s3["dwa_cv"][s]["success"])
    b = first(lambda s: zero["mppi_cv"][s]["collision_ped"] and zero["mppi_oracle"][s]["success"] and cv[s]["success"])
    c = first(lambda s: s1[s]["timeout"])
    d = first(lambda s: s1[s]["collision_static"])
    e = first(lambda s: lam[s]["timeout"] and cv[s]["success"])
    f = first(lambda s: short[s]["hit_passive"] == 1 and cv[s]["success"])
    big = C.E2_VALUES["lam"][-1]
    return {
        "1_geslaagd_S3": [("e1", s3["mppi_cv"][typical], "MPPI-CV")],
        "2_mppi_geslaagd_dwa_niet_S3": [("e1", s3["mppi_cv"][a], "MPPI-CV"), ("e1", s3["dwa_cv"][a], "DWA-CV")],
        "3_geen_marge_S3": [("e2", zero["mppi_cv"][b], "MPPI-CV, d_safe = 0"), ("e2", zero["mppi_oracle"][b], "MPPI-oracle, d_safe = 0"),
                            ("e1", s3["mppi_cv"][b], f"MPPI-CV, d_safe = {C.D_SAFE}")],
        "4_mppi_mislukt_S1": [("e1", s1[c], "MPPI-CV"), ("e1", s1[d], "MPPI-CV")],
        "5_lambda_te_hoog_S3": [("e1", s3["mppi_cv"][e], f"MPPI-CV, lambda = {C.LAMBDA}"), ("e2", lam[e], f"MPPI-CV, lambda = {big}")],
        "6_horizon_te_kort_S3": [("e1", s3["mppi_cv"][f], f"MPPI-CV, N = {C.N}"), ("e2", short[f], "MPPI-CV, N = 10")]}


def replay(task):
    """Speel één run na. Geeft (beelden, log) en controleert het resultaat tegen de rij uit runs.csv."""
    experiment, row, video = task
    import demo
    from simulate import run
    from world import make_world
    options = {}
    if row["planner"].startswith("mppi"):
        options = dict(lam=row["lam"], N=int(row["N"]), K=int(row["K"]), d_safe=row["d_safe"])
    recorder = demo.Recorder() if video else None
    on_step = (lambda env, pl, x, q, pred, k: recorder(env, pl, x, q, pred, k) if k % 2 == 0 else None) if video else None
    m, log = run(make_world(row["scenario"], int(row["seed"])), row["planner"], on_step=on_step, **options)
    same = m["outcome"] == row["outcome"] and abs(m["end_time"] - row["end_time"]) < 1e-9
    if np.isfinite(row["d_min"]):
        same = same and abs(m["d_min"] - row["d_min"]) < 1e-9
    if not same:
        raise RuntimeError(f"naspelen wijkt af van {experiment}/runs.csv: {row['planner']} seed {row['seed']}: {m['outcome']}")
    return (recorder.frames if video else []), log


def write_gif(name, panels, results):
    """Panelen naast elkaar, 2x versneld (boven 30 s: 4x). Het laatste beeld blijft 2 s staan."""
    size, font = 400, ImageFont.truetype(FONT, 15)
    step = 2 if max(len(frames) for frames, _ in results) * 0.2 > 30 else 1
    count = max(len(frames) for frames, _ in results)
    images = []
    for i in [*range(0, count - 1, step), count - 1]:
        sheet = Image.new("RGB", (size * len(panels), size + 42), "white")
        draw = ImageDraw.Draw(sheet)
        for j, ((_, row, label), (frames, _)) in enumerate(zip(panels, results)):
            ended = i >= len(frames) - 1
            frame = Image.fromarray(frames[min(i, len(frames) - 1)]).crop((0, 30, 640, 640))
            sheet.paste(frame.resize((size, 381)), (size * j, 0))
            t = row["end_time"] if ended else 0.2 * i
            draw.text((size * j + 8, 384), f"{label}   {row['scenario']}, seed {int(row['seed'])}", INK, font)
            draw.text((size * j + 8, 406), f"t = {t:.1f} s   " + (ENDS[row["outcome"]] if ended else ""),
                      (GREEN if row["success"] else RED) if ended else INK, font)
        images.append(sheet.quantize(96, dither=Image.Dither.NONE))
    images[0].save(os.path.join(OUT, name + ".gif"), save_all=True, append_images=images[1:] + [images[-1]] * 20,
                   duration=100, loop=0, optimize=False)


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"), dpi=250, bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)


def figure_panels(name, panels, results):
    """Gereden banen. Auto en voetgangers op het eindmoment zijn ingekleurd."""
    n = len(panels)
    fig, axes = plt.subplots(1, n, figsize=(2.35 * n if n > 1 else WIDTH, 2.7 if n > 1 else 3.5), sharey=True, squeeze=False)
    for ax, (_, row, label), (_, log) in zip(axes[0], panels, results):
        colour, x = PLANNERS[row["planner"]][1], log["state"]
        draw_garage(ax, log["pillars"])
        ax.plot(*log["path"].T, ":", color=MUTED, lw=0.9)
        ax.plot(*x[:, :2].T, color=colour, lw=1.3)
        for k in range(0, len(x), 25):
            draw_car(ax, x[k], fill=False, ec=colour, lw=0.5)
        draw_car(ax, x[-1], color=GREEN if row["success"] else RED, zorder=5)
        for i in range(log["peds"].shape[1]):
            q = log["peds"][:, i]
            ax.plot(*q.T, color=RED, lw=0.8)
            k = int(np.ceil(log["t_switch"][i] / C.DT))
            if row["scenario"] == "S3" and k < len(q):
                ax.plot(*q[k], "*", color=RED, ms=5)
            if np.isfinite(q[-1]).all():
                ax.add_patch(plt.Circle(q[-1], C.PED_RADIUS, fc="#f5b5bd", ec=RED, lw=0.8, zorder=4))
        ax.set_title(f"{label.replace('lambda', chr(955))}\n{row['scenario']}, seed {int(row['seed'])}: "
                     f"{ENDS[row['outcome']].lower()}, {row['end_time']:.1f} s", fontsize=6.5 if n > 1 else 8)
    axes[0][0].set_ylabel("y [m]")
    save(fig, name)


def figure_failures(e1):
    """Waar eindigen alle mislukte runs van E1?"""
    fig, axes = plt.subplots(1, 2, figsize=(5.2, 2.9), sharey=True)
    for ax, planner in zip(axes, ("mppi_cv", "dwa_cv")):
        rows = [r for r in select(e1, planner=planner) if not r["success"]]
        draw_garage(ax, [])
        ax.plot(*np.load(os.path.join(SOURCE, "e1", "traj", f"S0_{planner}_default_0000.npz"))["path"].T, ":", color=MUTED, lw=0.9)
        for outcome, marker, text in (("timeout", "o", "timeout"), ("collision_static", "X", "wall/pillar collision")):
            ends = [np.load(os.path.join(SOURCE, "e1", "traj", run_all.traj_name(
                dict(r, value="", param="default"))))["state"][-1] for r in rows if r["outcome"] == outcome]
            if ends:
                ax.scatter(*np.array(ends)[:, :2].T, s=16, marker=marker, alpha=0.65, color=PLANNERS[planner][1] if marker == "o" else RED,
                           lw=0, label=f"{text} ({len(ends)})", zorder=4)
        ax.set_title(f"{PLANNERS[planner][0]}: {len(rows)} of 400 runs fail (S0-S3)", fontsize=7.5)
        ax.legend(loc="lower right", fontsize=6)
    axes[0].set_ylabel("y [m]")
    save(fig, "7_waar_gaat_het_mis_E1")


def main():
    ap = argparse.ArgumentParser(description="Voorbeeldruns als figuren en video's")
    ap.add_argument("--no-video", action="store_true")
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    e1, e2 = (load(os.path.join(SOURCE, e)) for e in ("e1", "e2"))
    examples = choose(e1, e2)
    tasks = [(experiment, row, not args.no_video) for panels in examples.values() for experiment, row, _ in panels]
    with get_context("spawn").Pool(args.workers) as pool:
        results = pool.imap(replay, tasks)
        for name, panels in examples.items():
            mine = [next(results) for _ in panels]
            figure_panels(name, panels, mine)
            if not args.no_video:
                write_gif(name, panels, mine)
            print(name, [(r["scenario"], r["planner"], int(r["seed"]), r["outcome"], round(r["end_time"], 1)) for _, r, _ in panels], flush=True)
    figure_failures(e1)
    print(f"alle {len(tasks)} runs eindigen precies zoals in runs.csv -> {OUT}")


if __name__ == "__main__":
    main()
