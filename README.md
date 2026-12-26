# PDM project – groep 30: MPPI door een parkeergarage met voetganger

MPPI (NumPy) plant, PyBullet voert uit, matplotlib maakt de plots.

## Installeren (Linux)
```bash
python3 -m venv ~/pdm
source ~/pdm/bin/activate
pip install -r requirements.txt
```

## Draaien
```bash
python simulate.py          # één run met 3D-venster
python simulate.py --nogui  # zonder venster
python plots.py             # plot van de laatste run
```

## Structuur
| Bestand | Wat | Status |
|---|---|---|
| `config.py` | alle parameters; garage-indeling zoals Fig. 1 van het rapport (8 x 8 m) | klaar |
| `dynamics.py` | kinematisch bicycle model | klaar |
| `garage_env.py` | PyBullet: garage, auto, voetganger, botsingen | klaar |
| `simulate.py` | hoofdloop: meten → plannen → uitvoeren | klaar |
| `pedestrian.py` | gedrag voetganger + voorspelling | basis |
| `mppi.py` | MPPI-planner | placeholder |
| `run_experiments.py` | alle runs + metrics naar CSV | leeg |
| `plots.py` | grafieken voor het rapport | basis |

Nu rijdt de auto met een vaste input rechtdoor en botst tegen de muur. Dat is
de bedoeling: de planner moet nog gemaakt worden.

## Stappenplan
1. Basis: structuur + simulatie draait ✔
2. Referentiepad: concept-waypoints staan in config.py; verfijnen + kosttermen s, e_lat
3. MPPI implementeren → auto haalt het doel zonder voetganger (S0)
4. Voetganger: gedrag S1–S4, constant-velocity-voorspelling, oracle
5. Experimenten: seeds, randomisatie, metrics, baseline-planner
6. Plots en tabellen voor het rapport
