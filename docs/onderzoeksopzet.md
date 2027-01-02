# Onderzoeksopzet (scope) en waar die in de code staat

> How does pedestrian unpredictability affect MPPI performance in a parking garage, and how do safety margins and planner
> parameters influence its robustness?

Dit is de vastgestelde scope, per onderdeel met de code. Invullingen die de scope openliet staan in
[keuzes_implementatie.md](keuzes_implementatie.md).

| Deel van de vraag | Experiment |
|---|---|
| effect van onvoorspelbaarheid | **E1**: S0–S3, MPPI-CV tegen MPPI-oracle (bovengrens) en DWA-CV (ondergrens) |
| invloed van marge en parameters | **E2**: d_safe, λ, N en K één voor één, in S3; bij d_safe ook MPPI-oracle |

## Pipeline
```
seed -> garage + pilaren -> RRT* -> glad referentiepad -+-> MPPI + CV       (onze methode)
                                                        +-> MPPI + oracle   (bovengrens)
                                                        +-> DWA  + CV       (ondergrens)
                                                             -> PyBullet, stap van 0,1 s
```

| Scope | Code |
|---|---|
| Kinematisch bicycle model met grenzen op a, δ, v | `dynamics.step`, `rollout` |
| PyBullet voert uit en detecteert botsingen | `garage_env.GarageEnv.apply`, `_check_contact` |
| RRT\* plant één keer per run, met vaste seed | `rrt_star.rrt_star`, aangeroepen in `world.make_world` |
| Gladstrijken voor e_lat | `reference_path.shortcut`, `smooth`, `spline` |
| Geen handgemaakt pad meer | `REF_WAYPOINTS` is verwijderd uit `config.py` |
| MPPI met kosten (8) | `mppi.MPPI`, `costs.TrajectoryCost` |
| DWA met dezelfde kosten, predictor, marge, limieten en pad | `dwa.DWA`, `costs.TrajectoryCost` |
| Predictors CV en oracle, als parameter van de run | `pedestrian.ConstantVelocity`, `Oracle`; `simulate.PLANNERS` |

## Omgeving
| Scope | Code |
|---|---|
| 8 × 8 m, vaste muren | `config.WALLS_FRAC`, `garage_env._build_garage` |
| 5 willekeurige pilaren, straal 0,2 m, 0,5 m vrije ruimte, vrij bij start en doel | `world.draw_pillars`, `config.PILLAR_*` |
| Opnieuw trekken met seed + 10 000 als het niet lukt, aantal loggen | `world.make_world`, kolom `redraws` |
| 3 voetgangers, straal 0,15 m, 0,2–0,4 m/s, rechte vrije lijn over het pad | `pedestrian.draw_pedestrians`, `crossing_lines` |
| Kruispunten ≥ 4 m uit elkaar, timing met willekeurige verschuiving | `config.PED_SPACING`, `PED_MEET_*` |
| Alles uit één run-seed | `world.generators`, `world.mppi_seed` |

## Scenario's — `world.SCENARIOS`
| | Muren | 5 pilaren | 3 voetgangers | Verdubbelen |
|---|:-:|:-:|:-:|:-:|
| S0 | ✔ | – | – | – |
| S1 | ✔ | ✔ | – | – |
| S2 | ✔ | ✔ | ✔ | – |
| S3 | ✔ | ✔ | ✔ | ✔ (`Pedestrian.t_switch`) |

Elk scenario voegt één factor toe: statische drukte, voetgangers, onvoorspelbaarheid. Verwachting uit de scope: de oracle gap is
vrijwel nul in S2 en zichtbaar in S3. Dat is een verwachting, geen resultaat.

## Experimenten — `run_all.py`
| Scope | Code | Runs |
|---|---|---|
| E1: 4 scenario's × 3 planners × 100 seeds | `jobs_e1` | 1200 |
| E2: 4 parameters × 4 waarden × 100 seeds + standaard | `jobs_e2`, `config.E2_VALUES` | 1700, waarvan 100 uit E1 overgenomen |
| E2-uitbreiding (besluit van Timo, 2 januari): MPPI-oracle bij dezelfde 5 waarden van d_safe | `jobs_e2`, `analyze.analyze_e2_oracle` | 500, waarvan 100 uit E1 overgenomen |
| Afstellen op seeds 1000–1019, nooit op 0–99 | `jobs_tune`, `choose_best` | 1920 |
| Rekentijd met 1 worker | `jobs_timing` | 90 |

E2-waarden: d_safe 0 / 0,25 / **0,5** / 0,75 / 1,0 m; λ 0,1 / 0,3 / **1** / 3 / 10 × standaard; N 10 / 20 / **30** / 40 / 50;
K 100 / 250 / **500** / 1000 / 2000. Σ wordt niet gevarieerd.

## Metrics en statistiek
Definities: [technische_notities.md](technische_notities.md) §9. Berekening: `simulate.run`, `analyze.py`, `statistics_tools.py`.

## Uitbreiding na E1 en E2
**E3** toetst de belangrijkste bevinding met nieuwe seeds en voegt ×3 en omkeren toe: [vervolgexperiment_e3.md](vervolgexperiment_e3.md).

## Buiten scope
Handgemaakt pad, verbeteringen aan MPPI, variatie van Σ, voetgangers die stoppen (omkeren alleen in E3), andere predictors, MPC.
