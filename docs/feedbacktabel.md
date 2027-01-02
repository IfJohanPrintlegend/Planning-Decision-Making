# Feedback van de docenten: waar staat het?

| # | Feedback | Invulling | Waar | Nog zelf doen |
|---|---|---|---|---|
| A1 | Termen in vergelijkingen uitleggen | elk symbool met eenheid en waarde | `technische_notities.md` §6–7 | overnemen in het verslag |
| A2 | Echte simulator | PyBullet voert uit en detecteert botsingen | `garage_env.py` | – |
| A3 | Obstakels randomiseren | 5 pilaren en 3 voetgangers per seed | `world.py`, `pedestrian.py` | – |
| A4 | RRT voor het globale pad | RRT\* vervangt het handgemaakte pad | `rrt_star.py` | – |
| V1 | Andere lokale planner als baseline | DWA, zelfde pad en kosten | `dwa.py`, E1 | – |
| V2 | Oracle heeft genoeg botsingen nodig | 3 voetgangers, verdubbelen in S3, oracle bij 5 veiligheidsmarges | `pedestrian.py`, E1, E2 | controleer na E1 het aantal botsingen van MPPI-CV |
| V3 | Begin met de belangrijkste parameters | d_safe, λ, N en K; Σ vast | E2 | – |
| V4 | Metrics goed definiëren | definities en tests | `technische_notities.md` §9 | overnemen in het verslag |
| V5 | MPPI implementeren, niet opnieuw uitvinden | standaard-MPPI volgens (5)–(14) | `mppi.py` | – |
