# Formaat van de resultaten

```
results/
  tune/ e1/ e2/ timing/     runs.csv, meta.json, traj/*.npz, errors.log (alleen bij fouten)
  tune/best.json            voorstel voor config.py
  tables/  figures/         gemaakt door analyze.py
  quick/                    dezelfde indeling voor de rooktest: geen resultaten
  demo/                     video's van demo.py
```
`results/` staat in `.gitignore`. `publish_results.py` kopieert de definitieve `runs.csv`, `meta.json`, `best.json`, tabellen en figuren naar
`eindresultaten/`, en die map gaat wel mee in git. De trajecten (`traj/`) blijven alleen op de laptop die de runs draaide.

## runs.csv: één regel per run
Lege cel = niet van toepassing. Een run die crasht staat niet in `runs.csv` maar in `errors.log`, en wordt bij een herstart
opnieuw geprobeerd.

| Kolom | Betekenis |
|---|---|
| experiment, scenario, planner, seed | `e1`…, `S0`–`S3`, `mppi_cv` / `mppi_oracle` / `dwa_cv`, run-seed |
| param, value | E2: gewijzigde parameter en waarde, anders `default`. Tune: gewichtenset `w0`–`w3` en nummer van de eigen instelling |
| K, N, lam, sigma_a, sigma_delta, d_safe | gebruikte instellingen; bij DWA is K het aantal kandidaten |
| w_progress, w_lateral, w_ped | gewichten w_s, w_d, w_p |
| dwa_n_speed, dwa_n_steer | raster van DWA |
| outcome | `goal`, `collision_pedestrian`, `collision_static`, `timeout` |
| success, collision_ped, collision_static, timeout | 0 of 1, tellen op tot 1 |
| d_min | kleinste afstand tot een voetganger [m], alleen S2 en S3 |
| travel_time | tijd tot het doel [s], alleen bij success |
| end_time | tijd waarop de run stopte [s] |
| plan_ms_mean, plan_ms_p95 | rekentijd per stap [ms]; voor het verslag uit `timing/` |
| rrt_length, path_length | lengte van het ruwe RRT\*-pad en van het referentiepad [m] |
| rrt_time, smooth_time | rekentijd van RRT\* en van het gladstrijken [s] |
| redraws | aantal verworpen omgevingen voor deze seed |
| encounters | aantal voetgangers dat binnen 1 m van de auto kwam |
| progress | hoe ver de auto langs het pad kwam (0–1) |
| ess_median | mediaan van het effectieve aantal MPPI-samples |
| hit_time, hit_speed | tijd [s] van de botsing en snelheid van de auto vlak ervoor [m/s] |
| hit_ped, hit_passive | welke voetganger (0–2, op volgorde langs het pad); 1 = auto stond (vrijwel) stil |
| hit_doubled | 1 = die voetganger was al verdubbeld (S3) |
| hit_since_switch | tijd van verdubbelen tot botsing [s]; negatief = botsing was eerder |
| hit_switch_to_meet | t_ontmoet − t_s [s] |
| hit_dist_at_switch | afstand achteras – voetganger op t_s [m] (S3) |
| wall_s | rekentijd van de hele run [s] |

## traj/*.npz
Naam: `<scenario>_<planner>_<param><value>_<seed>.npz`. Arrays per stap van 0,1 s: `state` (x, y, θ, v), `peds` (stap, voetganger, xy; NaN =
afwezig), `input` (a, δ), `plan_ms`, `ess`. Per run: `pillars`, `path`, `t_switch`. Standaardruns die E2 uit E1 overneemt, staan alleen in `e1/traj/`.

## meta.json
Alle config-waarden, hash van de relevante instellingen, Python- en pakketversies, en per keer starten: datum, commando, aantal
workers, git-commit en of er niet-gecommitte wijzigingen waren.

## best.json
`config`: regels om in `config.py` te zetten. `criterium`: de regel. `ranking`: alle 48 instellingen met hun score.

## tables/ (elk als .csv en .tex; de .tex gebruikt `booktabs`)
| Bestand | Inhoud |
|---|---|
| e1_overview | scenario × planner, alle metrics |
| e1_paired | MPPI-CV tegen DWA en tegen oracle: McNemar, verschil in d_min en t_f met bootstrap-interval |
| e1_oracle_gap | oracle gap per scenario |
| e1_collision_causes | botsingen van MPPI-CV: voorspelling tegen planner/scenario, rijdend tegen passief |
| e1_s3_collisions | elke botsing met een voetganger in S3 |
| worlds | padlengte, RRT\*-tijd en verworpen omgevingen |
| e2_overview | per parameter en waarde alle metrics, met rekentijd uit `timing/` als die er is |
| e2_oracle_d_safe | MPPI-CV tegen MPPI-oracle per veiligheidsmarge: success, botsingen, oracle gap en McNemar |
| timing | rekentijd per instelling, 1 worker |

Percentages: waarde (95%-Wilson-interval). Andere metrics: mediaan (interkwartielafstand).

## figures/ (PDF, één IEEE-kolom breed, trajectplot twee kolommen)
| Bestand | Inhoud |
|---|---|
| e1_success | success rate met Wilson-intervallen |
| e1_oracle_gap | oracle gap per scenario |
| e1_collision_causes | indeling van de botsingen |
| e1_s3_time_after_doubling | botsingen in S3 tegen de tijd sinds het verdubbelen |
| e1_dmin, e1_travel_time, e1_computation_time | boxplots |
| e2_d_safe, e2_lam, e2_N, e2_K | uitkomsten, d_min, t_f en rekentijd tegen de parameterwaarde |
| e2_oracle_d_safe | success en botsingen met voetgangers van MPPI-CV en MPPI-oracle tegen d_safe |
| s3_trajectories | MPPI-CV en DWA op één S3-seed: die met de travel time het dichtst bij de mediaan van MPPI-CV |
