# Feedback van de docent: status

| # | Opmerking | Stand op `main` | Wat er nu is | Bestanden | Controle | Status |
|---|---|---|---|---|---|---|
| 1 | Termen in vergelijkingen niet uitgelegd | geen kostenfunctie | elke term, eenheid en waarde gedefinieerd | `costs.py`, `docs/technische_notities.md` §3–4 | `test_kosten_per_term`, `test_mppi_update_…` | code klaar; **zelf in het rapport verwerken** |
| 2 | Echte simulator gebruiken | PyBullet aanwezig, stuurfout | wielaansturing met Ackermann, gemeten tegen het model | `garage_env.py` | `test_pybullet_*` | klaar |
| 3 | Obstakels randomiseren | vaste voetganger | positie, snelheid, lijn, timing en gedrag per seed | `pedestrian.py` | `test_scenario_*` | klaar |
| 4 | Globale baseline zoals RRT | vast pad | niet gebouwd | – | – | bewust weggelaten, zie onder |
| 5 | Lokale baseline bij een vast pad | geen | DWA voor een auto, zelfde kosten en model | `dwa.py` | E1, `test_planner_*` | klaar |
| 6 | Oracle alleen zinvol met genoeg botsingen | geen | oracle, moeilijker gedrag (S5), meetruis, d_safe = 0 | `simulate.py`, `pedestrian.py` | E5, `test_normale_planner_ziet_de_toekomst_niet` | klaar |
| 7 | Begin met de belangrijkste parameters | – | d_safe, K en N; λ en Σ niet gevarieerd | `run_experiments.py` | E3, E4 | klaar |
| 8 | Metrics goed definiëren | alleen de eindstatus | definities, CSV per run, intervallen | `simulate.py`, notities §7 | `test_uitkomsten_sluiten_elkaar_uit` | klaar; **zelf in het rapport verwerken** |
| 9 | MPPI implementeren, niet opnieuw uitvinden | placeholder | standaard MPPI | `mppi.py` | update onafhankelijk nagerekend in een test | klaar |

**Waarom geen RRT.** De docent noemt een vast referentiepad voldoende, met als voorwaarde een lokale
baseline. Die is er. RRT vergelijkt globale paden en beantwoordt de onderzoeksvraag over voorspelfouten
niet: beide planners volgen hetzelfde pad.
