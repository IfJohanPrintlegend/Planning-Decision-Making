# Resultaten

Alle tabellen staan ook als CSV in `tabellen/`, alle figuren als PNG en PDF in `grafieken/`. De figuren hebben
Engelse labels voor het rapport. Definities van de metrics: `docs/technische_notities.md`, §7. Alles komt uit
`results/*.csv` (3112 runs) en is opnieuw te maken met `python make_results.py`.

## Lees dit eerst

- **Veel botsingen komen niet door onvoorspelbaar gedrag.** Zonder meetruis vallen bij MPPI 10 van de 16
  botsingen vóór de gedragsverandering of in S1, met meetruis 15 van de 20. Het gaat steeds om dezelfde
  situaties: 2 seeds zonder en 3 met meetruis, die in S1 tot en met S5 elk vijf keer meetellen. De voetganger
  is dan net gaan lopen en kruist de auto bij het eerste kruispunt van hun routes.
- **De percentages lijken daardoor nauwkeuriger dan ze zijn.** De intervallen gaan uit van onafhankelijke runs.
  Voor de onderzoeksvraag kun je beter de botsingen na de omslag gebruiken (tabel 4).
- **Na de omslag botst MPPI minder vaak dan DWA:** 6 tegen 12 zonder en 5 tegen 17 met meetruis. Dat is een
  aanwijzing, geen bewijs. Per run geteld is het verschil met meetruis significant, maar per seed niet
  (tabel 5). Deze splitsing is bovendien pas achteraf bedacht. Meer seeds zijn nodig.
- **Snelheid telt het zwaarst.** Bijna alle botsingen zijn bij 1,0 m/s, waar de voetganger sneller is dan de
  auto (maximaal 0,8 m/s).

## 1. MPPI tegen DWA (E1)

| meetruis | planner | runs | succes | botsing voetganger (95%-interval) | botsing muur | timeout | min. afstand mediaan [m] | reistijd mediaan [s] |
|---|---|---|---|---|---|---|---|---|
| nee | DWA | 200 | 94.0% | 6.0% (3.5-10.2) | 0.0% | 0.0% | 0.24 | 25.05 |
| nee | MPPI | 200 | 91.5% | 8.0% (5.0-12.6) | 0.0% | 0.5% | 0.30 | 23.70 |
| ja | DWA | 200 | 87.5% | 11.0% (7.4-16.1) | 0.0% | 1.5% | 0.24 | 25.20 |
| ja | MPPI | 200 | 88.0% | 10.0% (6.6-14.9) | 0.0% | 2.0% | 0.29 | 23.60 |

![MPPI tegen DWA (E1)](grafieken/1_mppi_vs_dwa.png)

## 2. Per gedrag van de voetganger (E1, E2)

| meetruis | planner | scenario | runs | succes | botsing voetganger (95%-interval) | botsing muur | timeout | min. afstand mediaan [m] | reistijd mediaan [s] |
|---|---|---|---|---|---|---|---|---|---|
| nee | DWA | S0 geen voetganger | 20 | 100.0% | 0.0% (0.0-16.1) | 0.0% | 0.0% | - | 22.40 |
| nee | DWA | S1 loopt door | 40 | 100.0% | 0.0% (0.0-8.8) | 0.0% | 0.0% | 0.23 | 23.90 |
| nee | DWA | S2 stopt | 40 | 92.5% | 7.5% (2.6-19.9) | 0.0% | 0.0% | 0.24 | 25.10 |
| nee | DWA | S3 keert om | 40 | 85.0% | 15.0% (7.1-29.1) | 0.0% | 0.0% | 0.24 | 25.00 |
| nee | DWA | S4 versnelt | 40 | 100.0% | 0.0% (0.0-8.8) | 0.0% | 0.0% | 0.24 | 23.90 |
| nee | DWA | S5 aarzelt | 40 | 92.5% | 7.5% (2.6-19.9) | 0.0% | 0.0% | 0.21 | 25.50 |
| nee | MPPI | S0 geen voetganger | 20 | 100.0% | 0.0% (0.0-16.1) | 0.0% | 0.0% | - | 20.80 |
| nee | MPPI | S1 loopt door | 40 | 95.0% | 5.0% (1.4-16.5) | 0.0% | 0.0% | 0.31 | 25.05 |
| nee | MPPI | S2 stopt | 40 | 92.5% | 7.5% (2.6-19.9) | 0.0% | 0.0% | 0.26 | 23.80 |
| nee | MPPI | S3 keert om | 40 | 87.5% | 12.5% (5.5-26.1) | 0.0% | 0.0% | 0.30 | 23.70 |
| nee | MPPI | S4 versnelt | 40 | 95.0% | 5.0% (1.4-16.5) | 0.0% | 0.0% | 0.31 | 23.90 |
| nee | MPPI | S5 aarzelt | 40 | 87.5% | 10.0% (4.0-23.1) | 0.0% | 2.5% | 0.20 | 23.80 |
| ja | DWA | S1 loopt door | 40 | 95.0% | 2.5% (0.4-12.9) | 0.0% | 2.5% | 0.25 | 23.80 |
| ja | DWA | S2 stopt | 40 | 87.5% | 12.5% (5.5-26.1) | 0.0% | 0.0% | 0.23 | 25.50 |
| ja | DWA | S3 keert om | 40 | 75.0% | 25.0% (14.2-40.2) | 0.0% | 0.0% | 0.23 | 24.95 |
| ja | DWA | S4 versnelt | 40 | 97.5% | 2.5% (0.4-12.9) | 0.0% | 0.0% | 0.25 | 23.80 |
| ja | DWA | S5 aarzelt | 40 | 82.5% | 12.5% (5.5-26.1) | 0.0% | 5.0% | 0.22 | 25.60 |
| ja | MPPI | S1 loopt door | 40 | 90.0% | 7.5% (2.6-19.9) | 0.0% | 2.5% | 0.31 | 22.90 |
| ja | MPPI | S2 stopt | 40 | 90.0% | 7.5% (2.6-19.9) | 0.0% | 2.5% | 0.28 | 24.10 |
| ja | MPPI | S3 keert om | 40 | 85.0% | 15.0% (7.1-29.1) | 0.0% | 0.0% | 0.27 | 23.60 |
| ja | MPPI | S4 versnelt | 40 | 92.5% | 7.5% (2.6-19.9) | 0.0% | 0.0% | 0.32 | 23.90 |
| ja | MPPI | S5 aarzelt | 40 | 82.5% | 12.5% (5.5-26.1) | 0.0% | 5.0% | 0.25 | 22.20 |

## 3. Aantal botsingen per scenario en loopsnelheid (20 runs per vakje)

| meetruis | planner | scenario | 0.5 m/s | 1.0 m/s |
|---|---|---|---|---|
| nee | DWA | S0 geen voetganger | 0 | n.v.t. |
| nee | DWA | S1 loopt door | 0 | 0 |
| nee | DWA | S2 stopt | 0 | 3 |
| nee | DWA | S3 keert om | 0 | 6 |
| nee | DWA | S4 versnelt | 0 | 0 |
| nee | DWA | S5 aarzelt | 0 | 3 |
| nee | MPPI | S0 geen voetganger | 0 | n.v.t. |
| nee | MPPI | S1 loopt door | 0 | 2 |
| nee | MPPI | S2 stopt | 0 | 3 |
| nee | MPPI | S3 keert om | 0 | 5 |
| nee | MPPI | S4 versnelt | 0 | 2 |
| nee | MPPI | S5 aarzelt | 1 | 3 |
| ja | DWA | S1 loopt door | 0 | 1 |
| ja | DWA | S2 stopt | 0 | 5 |
| ja | DWA | S3 keert om | 0 | 10 |
| ja | DWA | S4 versnelt | 0 | 1 |
| ja | DWA | S5 aarzelt | 0 | 5 |
| ja | MPPI | S1 loopt door | 0 | 3 |
| ja | MPPI | S2 stopt | 0 | 3 |
| ja | MPPI | S3 keert om | 0 | 6 |
| ja | MPPI | S4 versnelt | 0 | 3 |
| ja | MPPI | S5 aarzelt | 2 | 3 |

![Aantal botsingen per scenario en loopsnelheid (20 runs per vakje)](grafieken/3_loopsnelheid.png)

## 4. Botsingen vóór en na de gedragsverandering (S1-S5, 200 runs per rij)

| meetruis | planner | botsingen | vóór omslag, of S1 | waarvan verschillende seeds | na omslag | na omslag in S2 | na omslag in S3 | na omslag in S4 | na omslag in S5 |
|---|---|---|---|---|---|---|---|---|---|
| nee | DWA | 12 | 0 | 0 | 12 | 3 | 6 | 0 | 3 |
| nee | MPPI | 16 | 10 | 2 | 6 | 1 | 3 | 0 | 2 |
| ja | DWA | 22 | 5 | 1 | 17 | 4 | 9 | 0 | 4 |
| ja | MPPI | 20 | 15 | 3 | 5 | 0 | 3 | 0 | 2 |

![Botsingen vóór en na de gedragsverandering (S1-S5, 200 runs per rij)](grafieken/2_voor_en_na_omslag.png)

## 5. Gepaarde vergelijking MPPI tegen DWA

| meetruis | telling | paren | alleen MPPI botst | alleen DWA botst | p per run | p per seed | reistijd MPPI-DWA [s] |
|---|---|---|---|---|---|---|---|
| nee | alle botsingen | 200 | 8 | 4 | 0.388 | 1.000 | -1.51 |
| nee | alleen na omslag | 152 | 2 | 4 | 0.688 | 1.000 | -1.37 |
| ja | alle botsingen | 200 | 11 | 13 | 0.839 | 0.549 | -1.30 |
| ja | alleen na omslag | 148 | 2 | 13 | 0.007 | 0.180 | -1.10 |

## 6. Veiligheidsmarge (E3, MPPI, met meetruis)

| d_safe [m] | runs | succes | botsing voetganger (95%-interval) | botsing muur | timeout | min. afstand mediaan [m] | reistijd mediaan [s] |
|---|---|---|---|---|---|---|---|
| 0.0 | 200 | 83.0% | 16.5% (12.0-22.3) | 0.0% | 0.5% | 0.11 | 20.90 |
| 0.15 | 200 | 84.5% | 14.0% (9.9-19.5) | 0.0% | 1.5% | 0.18 | 21.70 |
| 0.3 | 200 | 88.0% | 10.0% (6.6-14.9) | 0.0% | 2.0% | 0.29 | 23.60 |
| 0.45 | 200 | 85.5% | 10.5% (7.0-15.5) | 0.0% | 4.0% | 0.41 | 23.80 |
| 0.6 | 200 | 85.0% | 7.5% (4.6-12.0) | 0.5% | 7.0% | 0.54 | 24.00 |

![Veiligheidsmarge (E3, MPPI, met meetruis)](grafieken/4_veiligheidsmarge.png)

## 7. Samples K en horizon N (E4, MPPI, met meetruis; rekentijd apart gemeten)

| K | N | runs | succes | botsing voetganger (95%-interval) | botsing muur | timeout | min. afstand mediaan [m] | reistijd mediaan [s] | rekentijd [ms] |
|---|---|---|---|---|---|---|---|---|---|
| 50 | 25 | 100 | 88.0% | 5.0% (2.2-11.2) | 0.0% | 7.0% | 0.28 | 23.45 | 1.9 |
| 100 | 25 | 100 | 90.0% | 8.0% (4.1-15.0) | 0.0% | 2.0% | 0.28 | 23.95 | 2.4 |
| 250 | 25 | 100 | 91.0% | 9.0% (4.8-16.2) | 0.0% | 0.0% | 0.28 | 23.70 | 3.8 |
| 500 | 25 | 100 | 92.0% | 7.0% (3.4-13.7) | 0.0% | 1.0% | 0.29 | 23.90 | 5.7 |
| 1000 | 25 | 100 | 86.0% | 1.0% (0.2-5.4) | 0.0% | 13.0% | 0.28 | 23.80 | 11.4 |
| 500 | 10 | 100 | 33.0% | 6.0% (2.8-12.5) | 3.0% | 58.0% | 0.34 | 29.40 | 2.1 |
| 500 | 15 | 100 | 77.0% | 2.0% (0.6-7.0) | 0.0% | 21.0% | 0.29 | 24.60 | 3.2 |
| 500 | 35 | 100 | 92.0% | 6.0% (2.8-12.5) | 0.0% | 2.0% | 0.30 | 21.40 | 8.7 |

![Samples K en horizon N (E4, MPPI, met meetruis; rekentijd apart gemeten)](grafieken/5_samples_en_horizon.png)

## 8. Oracle (E5, zonder meetruis)

| d_safe [m] | voorspelling | runs | succes | botsing voetganger (95%-interval) | botsing muur | timeout | min. afstand mediaan [m] | reistijd mediaan [s] | botsingen na omslag |
|---|---|---|---|---|---|---|---|---|---|
| 0.0 | constante snelheid | 100 | 91.0% | 8.0% (4.1-15.0) | 0.0% | 1.0% | 0.10 | 20.90 | 7 |
| 0.0 | echte toekomst (oracle) | 100 | 99.0% | 1.0% (0.2-5.4) | 0.0% | 0.0% | 0.09 | 20.90 | 0 |
| 0.3 | constante snelheid | 100 | 97.0% | 3.0% (1.0-8.5) | 0.0% | 0.0% | 0.31 | 23.40 | 3 |
| 0.3 | echte toekomst (oracle) | 100 | 100.0% | 0.0% (0.0-3.7) | 0.0% | 0.0% | 0.28 | 23.95 | 0 |

![Oracle (E5, zonder meetruis)](grafieken/6_oracle.png)

## Momentopname van MPPI

Vlak voor de voetganger omkeert (S3): de voorspelling (oranje) wijst vooruit, de echte route (groen) gaat terug.

![MPPI](grafieken/7_mppi_momentopname.png)
