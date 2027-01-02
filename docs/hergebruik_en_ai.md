# Hergebruik van code en gebruik van AI

Feitelijk overzicht als input voor het Statements-gedeelte. Dit is geen verslagtekst; schrijf die zelf.

## Herkomst per bestand
| Bestand | Herkomst |
|---|---|
| `config.py` | `main` (garage, auto, start, doel) en Claude; RRT\*, voetgangers en experimenten nieuw |
| `dynamics.py` | `main` en Claude, ongewijzigd |
| `garage_env.py` | `main` en Claude (Ackermann-aansturing); meerdere voetgangers en botsing via contactpunten nieuw; **carrosserieblok in de URDF naar een idee uit codex** |
| `mppi.py`, `dwa.py` | Claude; α van 0,98 naar 0 |
| `costs.py` | Claude; meerdere voetgangers nieuw |
| `reference_path.py` | projectie uit Claude; shortcutting, gladstrijken en keuring nieuw |
| `simulate.py`, `demo.py` | opzet uit Claude, grotendeels herschreven |
| `rrt_star.py`, `world.py`, `pedestrian.py`, `run_all.py`, `analyze.py` | nieuw |
| `statistics_tools.py` | Wilson uit Claude; McNemar en bootstrap nieuw |
| `tests/` | `test_model_en_simulator.py` grotendeels uit Claude, de rest nieuw |

Ook naar een idee uit codex: bij hervatten controleren of de instellingen gelijk zijn.
"Claude" = branch `claude/project-thread-v0g3a4`, "codex" = branch `feature/codex-improvements`, `main` = het gezamenlijke skelet.

## Externe bibliotheken
| Pakket | Waarvoor |
|---|---|
| PyBullet 3.2.7 | simulator; ook het model `racecar.urdf` en de vloer uit `pybullet_data` |
| NumPy | rekenen en random getallen |
| Matplotlib, Pillow | figuren en video |
| pytest | tests |

Zelf geschreven, zonder planningsbibliotheek: RRT\*, het gladstrijken, MPPI, DWA en de statistiek. Er is geen code van internet
of van andere groepen gekopieerd. De algoritmes komen uit de literatuur:
- RRT\*: Karaman & Frazzoli, *Sampling-based algorithms for optimal motion planning*, IJRR 2011.
- MPPI: Williams, proefschrift Georgia Tech 2019; college 07 van RO47005.
- DWA: Fox, Burgard & Thrun, *The dynamic window approach to collision avoidance*, 1997.

## Gebruik van AI
- Claude (Claude Code) schreef de code, tests en technische documentatie in deze branch, op basis van de scope van de groep.
- De branch codex is eerder met een ander AI-hulpmiddel gemaakt (te zien aan de branchnaam; laat Otto dit bevestigen).
- De groep bepaalde onderzoeksvraag, scope, scenario's, metrics en experimenten, en keurde de keuzes in
  [keuzes_implementatie.md](keuzes_implementatie.md) goed of af.
- De projectbeschrijving maakt de groep verantwoordelijk voor alle code: lees en controleer die dus zelf.
