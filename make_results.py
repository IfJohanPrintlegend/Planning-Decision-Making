"""
make_results.py -- MAP MET RESULTATEN VOOR HET RAPPORT
======================================================
Leest results/*.csv (gemaakt door run_experiments.py) en vult resultaten/ met:
  grafieken/  PNG (300 dpi) en PDF
  tabellen/   één CSV per tabel
  OVERZICHT.md  alle tabellen met uitleg
Er worden geen nieuwe runs gedraaid, behalve één voor de MPPI-momentopname.

    python make_results.py
"""
import csv
import os
import shutil
from math import comb
import numpy as np
import plots
from plots import BLUE, ORANGE, finish, plt, rate, save
from run_experiments import DYNAMIC, group, load, wilson

OUT = "resultaten"
NAMES = {"S0": "S0 geen voetganger", "S1": "S1 loopt door", "S2": "S2 stopt", "S3": "S3 keert om",
         "S4": "S4 versnelt", "S5": "S5 aarzelt"}
NOISE = {0.0: "nee", 1.0: "ja"}
BEFORE, AFTER = "#b0b0b0", "#6a4ce2"


def after_switch(r):
    """Botsing met de voetganger nadat die van gedrag veranderde. In S1 verandert er niets."""
    return bool(r["collision_ped"]) and r["behaviour"] != "S1" and r["time"] > r["t_switch"]


def before_switch(r):
    return bool(r["collision_ped"]) and not after_switch(r)


def pct(k, n):
    lo, hi = wilson(k, n)
    return f"{100 * k / n:.1f}% ({100 * lo:.1f}-{100 * hi:.1f})"


def med(rows, key):
    values = [r[key] for r in rows if r[key] == r[key]]
    return f"{np.median(values):.2f}" if values else "-"


def outcome_columns(rows):
    """Vaste kolommen voor elke tabel met uitkomsten."""
    n = len(rows)
    count = lambda key: int(sum(r[key] for r in rows))                    # noqa: E731
    return {"runs": n, "succes": f"{100 * count('success') / n:.1f}%",
            "botsing voetganger (95%-interval)": pct(count("collision_ped"), n),
            "botsing muur": f"{100 * count('collision_static') / n:.1f}%",
            "timeout": f"{100 * count('timeout') / n:.1f}%",
            "min. afstand mediaan [m]": med(rows, "min_ped_clearance"),
            "reistijd mediaan [s]": med(rows, "travel_time")}


def sign_test(b, c):
    """Exacte tekentoets (McNemar) voor b tegen c."""
    n = b + c
    return min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n) if n else 1.0


def paired_test(pairs, hit):
    """Scenario's waarin precies één planner botst, met twee p-waarden.

    Per run geteld is te optimistisch: S1-S5 met dezelfde seed zijn gelijk tot de omslag, dus
    één situatie kan vijf keer meetellen. Per seed geteld telt elke situatie één keer.
    """
    seeds = {}
    for m, d in pairs:
        seeds.setdefault((m["seed"], m["nominal_speed"]), []).append(int(hit(m)) - int(hit(d)))
    diffs = [x for xs in seeds.values() for x in xs]
    per_seed = [sum(xs) for xs in seeds.values()]
    b, c = sum(x > 0 for x in diffs), sum(x < 0 for x in diffs)
    return b, c, sign_test(b, c), sign_test(sum(x > 0 for x in per_seed), sum(x < 0 for x in per_seed))


def tables(e1, e3, e4, e5, timing):
    key = lambda r: (r["behaviour"], r["nominal_speed"], r["seed"])       # noqa: E731
    out = {}
    out["1_mppi_vs_dwa", "MPPI tegen DWA (E1)"] = [
        {"meetruis": NOISE[z], "planner": p.upper(), **outcome_columns([r for r in rs if r["behaviour"] != "S0"])}
        for (z, p), rs in group(e1, "noise", "planner").items()]
    out["2_per_scenario", "Per gedrag van de voetganger (E1, E2)"] = [
        {"meetruis": NOISE[z], "planner": p.upper(), "scenario": NAMES[b], **outcome_columns(rs)}
        for (z, p, b), rs in group(e1, "noise", "planner", "behaviour").items()]
    out["3_botsingen_per_snelheid", "Aantal botsingen per scenario en loopsnelheid (20 runs per vakje)"] = []
    for (z, p, b), rs in group(e1, "noise", "planner", "behaviour").items():
        row = {"meetruis": NOISE[z], "planner": p.upper(), "scenario": NAMES[b]}
        for v in (0.5, 1.0):
            sub = [r for r in rs if r["nominal_speed"] == v]
            row[f"{v} m/s"] = int(sum(r["collision_ped"] for r in sub)) if sub else "n.v.t."
        out["3_botsingen_per_snelheid", "Aantal botsingen per scenario en loopsnelheid (20 runs per vakje)"].append(row)
    title = "Botsingen vóór en na de gedragsverandering (S1-S5, 200 runs per rij)"
    out["4_voor_en_na_omslag", title] = []
    for (z, p), rs in group(e1, "noise", "planner").items():
        early = [r for r in rs if before_switch(r)]
        out["4_voor_en_na_omslag", title].append({
            "meetruis": NOISE[z], "planner": p.upper(), "botsingen": int(sum(r["collision_ped"] for r in rs)),
            "vóór omslag, of S1": len(early),
            "waarvan verschillende seeds": len({(r["seed"], r["nominal_speed"]) for r in early}),
            "na omslag": sum(map(after_switch, rs)),
            **{f"na omslag in {b}": sum(after_switch(r) for r in rs if r["behaviour"] == b) for b in DYNAMIC[1:]}})
    title = "Gepaarde vergelijking MPPI tegen DWA"
    out["5_gepaard", title] = []
    for z in (0.0, 1.0):
        by = {(r["planner"],) + key(r): r for r in e1 if r["noise"] == z and r["behaviour"] != "S0"}
        pairs = [(r, by[("dwa",) + k[1:]]) for k, r in by.items() if k[0] == "mppi"]
        late = [(m, d) for m, d in pairs if m["behaviour"] != "S1" and not before_switch(m) and not before_switch(d)]
        for name, ps, hit in (("alle botsingen", pairs, lambda r: r["collision_ped"] == 1),
                              ("alleen na omslag", late, after_switch)):
            b, c, p, p_seed = paired_test(ps, hit)
            dt = [m["travel_time"] - d["travel_time"] for m, d in ps if m["success"] and d["success"]]
            out["5_gepaard", title].append({
                "meetruis": NOISE[z], "telling": name, "paren": len(ps), "alleen MPPI botst": b,
                "alleen DWA botst": c, "p per run": f"{p:.3f}", "p per seed": f"{p_seed:.3f}",
                "reistijd MPPI-DWA [s]": f"{np.mean(dt):+.2f}"})
    out["6_veiligheidsmarge", "Veiligheidsmarge (E3, MPPI, met meetruis)"] = [
        {"d_safe [m]": d, **outcome_columns(rs)} for (d,), rs in group(e3, "d_safe").items()]
    title = "Samples K en horizon N (E4, MPPI, met meetruis; rekentijd apart gemeten)"
    ms = {k: np.mean([r["plan_ms_mean"] for r in rs]) for k, rs in group(timing, "planner", "K", "N").items()}
    out["7_samples_en_horizon", title] = [
        {"K": int(k), "N": int(n), **outcome_columns(rs), "rekentijd [ms]": f"{ms['mppi', k, n]:.1f}"}
        for (k, n), rs in sorted(group(e4, "K", "N").items(), key=lambda kv: (kv[0][1] != 25, kv[0]))]
    out["8_oracle", "Oracle (E5, zonder meetruis)"] = [
        {"d_safe [m]": d, "voorspelling": "echte toekomst (oracle)" if "oracle" in p else "constante snelheid",
         **outcome_columns(rs), "botsingen na omslag": sum(map(after_switch, rs))}
        for (d, p), rs in group(e5, "d_safe", "planner").items()]
    return out


def plot_timing_of_collisions(e1):
    data = group(e1, "noise", "planner", "behaviour")
    fig, axes = plt.subplots(2, 2, figsize=(7.1, 3.6), sharex=True, sharey=True, layout="constrained")
    for i, (z, noise) in enumerate(((0.0, "exact observations"), (1.0, "noisy observations"))):
        for j, p in enumerate(("mppi", "dwa")):
            ax = axes[i, j]
            early = [sum(map(before_switch, data[z, p, b])) for b in DYNAMIC]
            late = [sum(map(after_switch, data[z, p, b])) for b in DYNAMIC]
            ax.bar(range(5), early, 0.5, color=BEFORE, ec="white", lw=1.5, label="Before any behaviour change")
            ax.bar(range(5), late, 0.5, bottom=early, color=AFTER, ec="white", lw=1.5, label="After behaviour change")
            for x, total in enumerate(np.add(early, late)):
                ax.text(x, total + 0.2, str(total), ha="center", color=plots.INK, fontsize=7)
            finish(ax, title=f"{p.upper()}, {noise}", ylim=(0, 12), xticks=range(5), yticks=(0, 5, 10),
                   xticklabels=["S1\ncontinue", "S2\nstop", "S3\nreverse", "S4\naccelerate", "S5\nhesitate"])
            if j == 0:
                ax.set_ylabel("Collisions in 40 runs")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="outside lower center", ncol=2)
    save(fig, "e2_before_after_switch")


def plot_speed(e1):
    data = group([r for r in e1 if r["behaviour"] != "S0"], "noise", "nominal_speed", "planner")
    fig, ax = plt.subplots(figsize=(3.5, 2.2))
    ticks = [(0.0, 0.5), (0.0, 1.0), (1.0, 0.5), (1.0, 1.0)]
    for off, p, colour in ((-0.1, "mppi", BLUE), (0.1, "dwa", ORANGE)):
        for x, (z, v) in enumerate(ticks):
            rate(ax, x + off, data[z, v, p], colour, label=p.upper() if x == 0 else None)
    finish(ax, ylim=(-1, 36), xticks=range(4), ylabel="Pedestrian collisions [%]",
           xticklabels=[f"{v} m/s\n{'noisy' if z else 'exact'}" for z, v in ticks])
    ax.legend(loc="upper left")
    save(fig, "e2_walking_speed")


def write_table(rows, name):
    # utf-8-sig, zodat Excel de accenten goed leest
    with open(f"{OUT}/tabellen/{name}.csv", "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def markdown(rows):
    head = list(rows[0])
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    return "\n".join(lines + ["| " + " | ".join(str(r[h]) for h in head) + " |" for r in rows])


FIGURES = [("e1_mppi_vs_dwa", "1_mppi_vs_dwa"), ("e2_before_after_switch", "2_voor_en_na_omslag"),
           ("e2_walking_speed", "3_loopsnelheid"), ("e3_safety_margin", "4_veiligheidsmarge"),
           ("e4_sensitivity", "5_samples_en_horizon"), ("e5_oracle", "6_oracle"),
           ("mppi_samples", "7_mppi_momentopname")]
FIGURE_FOR = {"1_mppi_vs_dwa": "1_mppi_vs_dwa", "3_botsingen_per_snelheid": "3_loopsnelheid",
              "4_voor_en_na_omslag": "2_voor_en_na_omslag", "6_veiligheidsmarge": "4_veiligheidsmarge",
              "7_samples_en_horizon": "5_samples_en_horizon", "8_oracle": "6_oracle"}


def main():
    e1, e3, e4, e5, timing = (load(n) for n in ("E1", "E3", "E4", "E5", "TIMING"))
    for sub in ("grafieken", "tabellen"):
        os.makedirs(f"{OUT}/{sub}", exist_ok=True)
    for make in (plots.plot_e1, plots.plot_e3, plots.plot_e4, plots.plot_e5, plots.plot_samples):
        make()
    plot_timing_of_collisions(e1)
    plot_speed(e1)
    for src, dst in FIGURES:
        for ext in ("png", "pdf"):
            shutil.copy(f"figures/{src}.{ext}", f"{OUT}/grafieken/{dst}.{ext}")
    with open("docs/toelichting_resultaten.md", encoding="utf-8") as f:
        text = [f.read().rstrip()]
    for (name, title), rows in tables(e1, e3, e4, e5, timing).items():
        write_table(rows, name)
        text.append(f"## {name.replace('_', '. ', 1).split('.')[0]}. {title}\n\n{markdown(rows)}")
        if name in FIGURE_FOR:
            text.append(f"![{title}](grafieken/{FIGURE_FOR[name]}.png)")
    text.append("## Momentopname van MPPI\n\nVlak voor de voetganger omkeert (S3): de voorspelling (oranje) "
                "wijst vooruit, de echte route (groen) gaat terug.\n\n![MPPI](grafieken/7_mppi_momentopname.png)")
    with open(f"{OUT}/OVERZICHT.md", "w", encoding="utf-8") as f:
        f.write("\n\n".join(text) + "\n")
    print("->", OUT)


if __name__ == "__main__":
    main()
