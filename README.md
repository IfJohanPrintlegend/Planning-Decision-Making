# PDM project – groep 30: MPPI door een parkeergarage met voetgangers

RRT\* plant een pad, MPPI (of de baseline DWA) volgt het en ontwijkt voetgangers, PyBullet voert uit. Deze branch bevat het
volledige onderzoek: E1 (effect van onvoorspelbaarheid) en E2 (invloed van planner-parameters, met de oracle bij elke veiligheidsmarge).

## 1. Installeren
PyBullet heeft op Linux kant-en-klare pakketten tot en met **Python 3.11**. Met een nieuwere Python moet pip het zelf compileren.

```bash
python3.11 -m venv .venv            # of: uv venv --python 3.11 --seed .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m pytest -q                 # tests, ongeveer 1 minuut
```
In VS Code: *Python: Select Interpreter* → `.venv/bin/python`.

## 2. Het onderzoek draaien
```bash
# a. controle: alles met 2 seeds, naar results/quick/
python run_all.py --experiment all --quick --workers 4

# b. afstellen op de tuning-seeds 1000-1019
python run_all.py --experiment tune --workers 4
```
**c.** Zet de regels die dit commando afdrukt (ook in `results/tune/best.json`) zelf in `config.py` en commit dat. Vanaf nu staan de
instellingen vast. Verander ze niet meer nadat je evaluatieresultaten hebt gezien.

```bash
# d. E1, E2 en de analyse
python run_all.py --experiment all --workers 4

# e. rekentijd voor het verslag: 1 worker, doe verder niets op de computer
python run_all.py --experiment timing

# f. alleen tabellen en figuren opnieuw
python run_all.py --experiment analyze
```

**Geschatte looptijd** op een laptop met 4 kernen (Intel i7-1165G7), uit korte metingen van 32 tot 96 runs:

| Stap | Runs | 4 workers | 1 worker |
|---|---|---|---|
| tune | 1920 | ca. 45 min | ca. 1,5 uur |
| E1 | 1200 | ca. 25 min | ca. 50 min |
| E2 | 2200, waarvan 200 uit E1 | ca. 55 min | ca. 1,75 uur |
| timing | 90 | – | ca. 5 min |

Runs die stranden duren langer, dus reken op uitloop. De voortgangsbalk toont de geschatte resterende tijd.

- **Afgebroken?** Geef hetzelfde commando nog een keer; bestaande runs worden overgeslagen.
- **`config.py` veranderd?** Dan weigert het script om door te gaan in dezelfde map. Met `--fresh` begint het opnieuw en wordt de oude map
  hernoemd, niet gewist.
- **Fouten?** Die staan in `results/<experiment>/errors.log` en stoppen de rest niet.
- **`--seeds 20`** draait minder seeds. Daarna zonder deze optie starten vult aan tot 100.

### Vervolgexperiment E3
Toetst met 400 nieuwe seeds of een kleine veiligheidsmarge onvoorspelbare voetgangers opvangt (snelheid ×1, ×2, ×3 en omkeren). De opzet
en de hoofdtoets liggen vooraf vast in [docs/vervolgexperiment_e3.md](docs/vervolgexperiment_e3.md).
```bash
python run_all.py --experiment e3 --workers 4      # 6400 runs, 2 à 3 uur
python publish_results.py e3                       # kopieert naar eindresultaten_e3/
git add eindresultaten_e3 && git commit -m "Resultaten E3" && git push
```

## 3. Waar staan de resultaten?
| Map | Inhoud |
|---|---|
| `results/e1`, `e2`, `tune`, `timing` | `runs.csv` (één regel per run), `meta.json` (instellingen, versies, commit), `traj/` |
| `results/tables` | tabellen als CSV en LaTeX |
| `results/figures` | figuren als PDF |

Elke kolom en elk bestand: [docs/resultaten_formaat.md](docs/resultaten_formaat.md). 

`results/` zelf gaat niet mee in git. De **definitieve** resultaten wel, in de map `eindresultaten/`. Alle runs komen van één
laptop, zodat de hele groep dezelfde getallen in het verslag gebruikt. Na stap 2e, als alles compleet is:
```bash
python publish_results.py
git add eindresultaten && git commit -m "Eindresultaten" && git push
```
Het script weigert als er runs ontbreken of als `config.py` na de runs is veranderd.

## 4. Demo en één seed naspelen
```bash
python demo.py --scenario S3 --seed 0                            # live in het PyBullet-venster
python demo.py --scenario S3 --seed 0 --planner dwa_cv --video   # opnemen, naar results/demo/
python simulate.py --nogui --scenario S3 --seed 17               # alleen de getallen
```
Planners: `mppi_cv`, `mppi_oracle`, `dwa_cv`. Dezelfde seed met dezelfde `config.py` geeft dezelfde run als in het experiment (op dezelfde
pakketversies; alleen de rekentijd verschilt). Instellingen uit E2 speel je na door ze tijdelijk in `config.py` te zetten.

## 5. Scenario's
| | Muren | 5 willekeurige pilaren | 3 voetgangers | Snelheid verdubbelt |
|---|:-:|:-:|:-:|:-:|
| S0 | ✔ | | | |
| S1 | ✔ | ✔ | | |
| S2 | ✔ | ✔ | ✔ | |
| S3 | ✔ | ✔ | ✔ | ✔ |

## 6. Bestanden
| Bestand | Wat |
|---|---|
| `config.py` | alle instellingen |
| `world.py` | een seed wordt een omgeving: pilaren, pad, voetgangers |
| `rrt_star.py`, `reference_path.py` | globaal pad, gladstrijken, projectie op s en e_lat |
| `pedestrian.py` | voetgangers, predictors CV en oracle |
| `dynamics.py` | kinematisch bicycle model |
| `costs.py` | kostenfunctie, gedeeld door beide planners |
| `mppi.py`, `dwa.py` | de planner en de baseline |
| `garage_env.py` | PyBullet: garage, auto, voetgangers, botsingen |
| `simulate.py` | één run en de metrics |
| `run_all.py`, `analyze.py`, `statistics_tools.py` | experimenten, tabellen en figuren, statistiek |
| `publish_results.py` | definitieve resultaten naar `eindresultaten/` kopiëren |
| `examples.py` | voorbeeldruns als figuur en video, naar [voorbeelden/](voorbeelden/README.md) |
| `analyze_e3.py` | tabellen en figuur van E3 |
| `demo.py` | afspelen en opnemen |
| `tests/` | automatische tests |

## 7. Documentatie
- [onderzoeksopzet.md](docs/onderzoeksopzet.md): de scope, met per onderdeel de code
- [vervolgexperiment_e3.md](docs/vervolgexperiment_e3.md): opzet van E3, vooraf vastgelegd
- [technische_notities.md](docs/technische_notities.md): vergelijkingen, symbolen, algoritmes, seeds, metrics
- [keuzes_implementatie.md](docs/keuzes_implementatie.md): keuzes waar de scope niets zei, **lees deze na**
- [resultaten_formaat.md](docs/resultaten_formaat.md), [hergebruik_en_ai.md](docs/hergebruik_en_ai.md), [feedbacktabel.md](docs/feedbacktabel.md)

## 8. Bekende beperkingen
- Voetgangers reageren niet op de auto en lopen langs een vaste rechte lijn.
- De auto is een schaalmodel van 46 cm en kan niet achteruit. Staat hij eenmaal met zijn neus tegen een pilaar, dan volgt een timeout.
- RRT\* plant voor een opgeblazen punt, niet voor de echte auto; de keuring van het pad vangt dat op.
