"""
publish_results.py -- DEFINITIEVE RESULTATEN IN GIT ZETTEN
==========================================================
    python publish_results.py         # E1, E2, tune en timing -> eindresultaten/
    python publish_results.py e3      # vervolgexperiment      -> eindresultaten_e3/

Kopieert na de grote runs de tabellen, figuren, runs.csv en meta.json uit results/ naar
eindresultaten/. Die map gaat wel mee in git, zodat de hele groep met dezelfde getallen werkt.
Het script controleert eerst of alles compleet is en met de huidige config.py is gedraaid.
Trajecten (traj/*.npz) en rooktests blijven achter in results/. Committen doe je zelf.
"""
import json
import os
import shutil
import sys
import config as C
import run_all

TARGET = os.path.join(run_all.ROOT, "eindresultaten")


def planned():
    seeds = range(C.EVAL_SEEDS)
    return dict(tune=run_all.jobs_tune(C.TUNE_SEEDS), e1=run_all.jobs_e1(seeds), e2=run_all.jobs_e2(seeds),
                timing=run_all.jobs_timing(C.TIMING_SEEDS))


def check(source, plan):
    """Lijst met problemen; leeg = alles klopt."""
    problems = []
    for experiment, jobs in plan.items():
        folder = os.path.join(source, experiment)
        rows = run_all.read_rows(folder)
        missing = {run_all.key_of(j) for j in jobs} - {run_all.key_of(r) for r in rows}
        if missing:
            problems.append(f"{experiment}: {len(missing)} van de {len(jobs)} runs ontbreken")
            continue
        if experiment == "tune":
            continue                 # afstellen gebeurde met de instellingen van daarvoor: dat hoort zo
        with open(os.path.join(folder, "meta.json")) as f:
            if json.load(f)["config_hash"] != run_all.config_hash(experiment):
                problems.append(f"{experiment}: gedraaid met andere instellingen dan config.py nu heeft")
    newest = max([os.path.getmtime(os.path.join(source, e, "runs.csv")) for e in plan if e != "tune"
                  if os.path.exists(os.path.join(source, e, "runs.csv"))], default=0)
    for name in ("tables", "figures"):
        folder = os.path.join(source, name)
        files = [os.path.join(folder, f) for f in os.listdir(folder)] if os.path.isdir(folder) else []
        if not files or max(map(os.path.getmtime, files)) < newest:
            problems.append(f"{name}: ontbreekt of is ouder dan de runs; draai eerst --experiment analyze")
    return problems


def overview(source, plan):
    lines = ["# Eindresultaten", "", "Gemaakt door `publish_results.py`, niet met de hand aanpassen. Gebruik voor het verslag alleen deze",
             "map. Uitleg per kolom en bestand: [docs/resultaten_formaat.md](../docs/resultaten_formaat.md).", "",
             "| Experiment | Runs | Laatst gestart | Git-commit | Niet-gecommitte wijzigingen |", "|---|---|---|---|---|"]
    for e, jobs in plan.items():
        with open(os.path.join(source, e, "meta.json")) as f:
            last = json.load(f)["sessions"][-1]
        lines.append(f"| {e} | {len(jobs)} | {last['date']} | `{last['git_commit'][:7]}` | "
                     f"{'ja' if last['uncommitted_changes'] else 'nee'} |")
    if "e3" in plan:
        lines += ["", "Opzet, hoofdtoets en spelregels: [docs/vervolgexperiment_e3.md](../docs/vervolgexperiment_e3.md)."]
    lines += ["", "## Tabellen", ""]
    for name in sorted(f for f in os.listdir(os.path.join(source, "tables")) if f.endswith(".csv")):
        lines.append(f"- [{name[:-4]}](tables/{name}) ([LaTeX](tables/{name[:-4]}.tex))")
    lines += ["", "## Figuren", ""]
    lines += [f"- [{name[:-4]}](figures/{name})" for name in sorted(os.listdir(os.path.join(source, "figures")))]
    return "\n".join(lines) + "\n"


def publish(source, target, plan):
    problems = check(source, plan)
    if problems:
        print("Nog niet klaar om te delen:\n  " + "\n  ".join(problems))
        return 1
    if os.path.exists(target) and not os.path.exists(os.path.join(target, "README.md")):
        print(f"{target} bestaat al en is niet door dit script gemaakt; er is niets veranderd")
        return 1
    fresh = target + ".nieuw"                       # eerst alles klaarzetten, dan pas de oude versie vervangen
    shutil.rmtree(fresh, ignore_errors=True)
    for name in ("tables", "figures"):
        shutil.copytree(os.path.join(source, name), os.path.join(fresh, name))
    for e in plan:
        os.makedirs(os.path.join(fresh, e))
        for name in ("runs.csv", "meta.json", "best.json", "errors.log"):
            if os.path.exists(os.path.join(source, e, name)):
                shutil.copy2(os.path.join(source, e, name), os.path.join(fresh, e, name))
    with open(os.path.join(fresh, "README.md"), "w") as f:
        f.write(overview(source, plan))
    shutil.rmtree(target, ignore_errors=True)
    os.rename(fresh, target)
    print(f"Klaar: {target}. Nu nog committen en pushen (zie README.md, stap 3).")
    return 0


if __name__ == "__main__":
    source = os.path.join(run_all.ROOT, "results")
    if sys.argv[1:] == ["e3"]:
        sys.exit(publish(os.path.join(source, "vervolg"), TARGET + "_e3", dict(e3=run_all.jobs_e3(C.E3_SEEDS))))
    if sys.argv[1:]:
        sys.exit("gebruik: python publish_results.py [e3]")
    sys.exit(publish(source, TARGET, planned()))
