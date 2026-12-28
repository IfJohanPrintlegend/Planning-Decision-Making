# PDM project – groep 30: MPPI door een parkeergarage met voetganger

MPPI en een DWA-baseline (NumPy) plannen, PyBullet voert uit, matplotlib maakt de plots.

## Installeren
pybullet heeft op Linux alleen kant-en-klare pakketten tot en met **Python 3.11**. Met een nieuwere
Python moet pip het zelf compileren (duurt lang, vereist `g++`).

```bash
python3.11 -m venv .venv            # of: uv venv --python 3.11 .venv
source .venv/bin/activate
pip install -r requirements.txt     # met uv: uv pip install -r requirements.txt
```
In VS Code: *Python: Select Interpreter* → `.venv/bin/python`.

## Draaien
```bash
python simulate.py                                     # MPPI, S1, met 3D-venster
python simulate.py --planner dwa --scenario S3         # baseline, voetganger keert om
python simulate.py --nogui --speed 1.0 --seed 4        # zonder venster
python simulate.py --oracle                            # planner kent de echte toekomst
python simulate.py --noise --dsafe 0.45                # meetruis, andere veiligheidsmarge
python plots.py                                        # baan van de laatste run
python plots.py --samples                              # MPPI-samples en voorspelling
python demo.py --scenario S3                           # video zonder venster
python -m pytest -q                                    # tests (ca. 20 s)
```

| Scenario | Voetganger |
|---|---|
| S0 | geen |
| S1 | loopt door met constante snelheid |
| S2 / S3 / S4 | stopt / keert om / versnelt op een willekeurig moment |
| S5 | aarzelt: stopt 0,5–2 s en loopt dan door (extra t.o.v. het voorlopige rapport) |

## Experimenten
```bash
python run_experiments.py --count                      # aantal runs, uit de configuratie berekend
python run_experiments.py --smoke                      # kleine controle, naar results/smoke
python run_experiments.py E1 E3 --seeds 20 --jobs 4    # selectie
python run_experiments.py                              # alles (3112 runs)
python run_experiments.py --summary                    # tabellen van bestaande CSV's
python plots.py --experiments                          # figuren naar figures/
python make_results.py                                 # map resultaten/ met grafieken en tabellen
```
Elke run is één regel in `results/<experiment>.csv`, ook als hij mislukt: scenario, seed, begin-
condities, planner en parameters, uitkomst, vrije afstand, reistijd en rekentijd. Definities staan in
[docs/technische_notities.md](docs/technische_notities.md).

## Structuur
| Bestand | Wat |
|---|---|
| `config.py` | alle parameters |
| `dynamics.py` | kinematisch bicycle model en rollouts |
| `reference_path.py` | glad pad, projectie op booglengte s en dwarsafwijking e_lat |
| `costs.py` | kostenfunctie, gedeeld door beide planners |
| `mppi.py` / `dwa.py` | de planner / de baseline, beide met `plan(observation, path)` |
| `pedestrian.py` | scenario's per seed, gedrag, constant-velocity-voorspelling, oracle |
| `garage_env.py` | PyBullet: garage, auto (Ackermann-aansturing), voetganger, botsingen |
| `simulate.py` | één run en de metrics |
| `run_experiments.py` / `plots.py` / `demo.py` | experimenten / figuren / video |
| `tests/` | automatische tests |
| `docs/` | wiskunde, metrics, validatie, resultaten, feedbacktabel, review voorlopig rapport |

## Bekende beperkingen
- De voetganger reageert niet op de auto en kan sneller zijn dan de auto (tot 1,1 m/s tegen 0,8 m/s;
  1,65 m/s in S4). Een deel van de botsingen is daardoor mogelijk niet te vermijden.
- De voetganger is een cilinder die langs een vaste lijn beweegt, geen fysisch lopend lichaam.
- De auto is een schaalmodel van 46 cm en kan niet achteruit.
- `results/` en `figures/` staan in `.gitignore`: maak ze opnieuw met de commando's hierboven.
