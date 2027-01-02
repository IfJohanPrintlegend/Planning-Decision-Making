# Vervolgexperiment E3: vangt een kleine marge onvoorspelbaarheid op?

**Vastgelegd en gecommit vóórdat één van de 400 seeds is gedraaid.** E3 is een uitbreiding van de oorspronkelijke scope, op besluit
van Timo op 2 januari 2027. De scope sloot omkeren uit; die keuze is bewust herzien. E1, E2 en `eindresultaten/` veranderen niet.

## Waarom
In E1 en E2 botste MPPI-CV vanaf d_safe = 0,25 m niet meer met voetgangers, en zonder marge 6 keer tegen 2 keer voor de oracle.
Dat idee kwam uit dezelfde data, en 5 tegen 1 ongelijke paren is te weinig voor een conclusie (p = 0,22). E3 toetst het met nieuwe seeds.

## Opzet
| | |
|---|---|
| Omgeving | S3: muren, 5 willekeurige pilaren, 3 voetgangers |
| Planners | MPPI-CV en MPPI-oracle, met de bevroren instellingen; geen DWA |
| Gedrag | `x1`, `x2`, `x3`: snelheid × 1, 2 of 3 op t_s (x1 is voorspelbaar zoals S2, x2 is precies S3); `reverse`: één keer omkeren |
| d_safe | 0 en 0,25 m |
| Seeds | 3000–3399, gelijk voor alle cellen |
| Runs | 4 × 2 × 2 × 400 = 6400 |

Per seed zijn pilaren, pad, looplijnen, loopsnelheden en aankomsttijden in alle 16 cellen gelijk. Alleen wat een voetganger vanaf t_s doet,
verschilt. De seeds overlappen niet met 0–99, 1000–1049, 2000–2001 of 4000–4059, ook niet na opnieuw trekken (+ k · 10 000).

## Het moment van omkeren
Bij x1, x2 en x3 is t_s gelijk aan S3: willekeurig vóór het kruispunt. Bij omkeren zou de voetganger dan van de route weglopen. Daarom keert hij om
**kort ná het oversteken: t_s ~ U(t_ontmoet, t_ontmoet + 1,0 s)**, en altijd vóór het eind van zijn lijn. Hij steekt dan een tweede keer
over, terwijl CV voorspelt dat hij doorloopt. Daarna loopt hij terug naar zijn beginpunt en verdwijnt.

De 1,0 s is gekozen op ontwikkelseeds 4002–4041 uit 0,5, 1,0 en 2,0 s. Maatstaf: in hoeveel runs komt een voetganger na het omkeren nog binnen
1 m van de auto? Dat was bij alle drie 37 van de 40, dus is de middelste genomen. Omdat het moment verschilt, is omkeren **geen punt op
de schaal** x1–x3 maar een andere soort verrassing.

## Hoofdtoets
> Botsingen met voetgangers bij **x2 en d_safe = 0**, MPPI-CV tegen MPPI-oracle op dezelfde 400 seeds: exacte tweezijdige McNemar-toets, α = 0,05.

Alle botsingen met voetgangers tellen mee, ook passieve. Dit is de enige bevestigende toets. Is de werkelijke verhouding zoals in E2 (5% tegen 1%
ongelijke paren), dan verwachten we ongeveer 20 tegen 4 paren.

## Ondersteunend
Beschrijvend, met p-waarden zonder correctie; noem ze verkennend:
- botsingen van MPPI-CV en oracle in alle 8 combinaties van gedrag en marge, met Wilson-intervallen;
- of het verschil met de oracle kleiner is bij d_safe = 0,25 m, en of het groeit van x1 naar x3;
- success, timeouts en botsingen met muren en pilaren;
- passieve botsingen (auto langzamer dan 0,05 m/s) apart.

**Ontmoeten ze elkaar echt?** Wie harder versnelt, is eerder op het kruispunt en kan de auto net missen. Daarom per cel:
`encounters` (voetgangers binnen 1 m, hele run) en `met_after_change` (voetgangers binnen 1 m ná t_s). Een run stopt bij een botsing, dus in cellen met veel
botsingen vallen deze aantallen lager uit. Dalen ze van x1 naar x3, dan is minder botsen geen bewijs dat de planner het beter doet.

## Wat we vooraf al weten uit de proef
Proefruns op ontwikkelseeds 4002–4018, 16 of 17 runs per cel, **geen resultaat**. Ze zijn niet gebruikt om de hoofdtoets te kiezen.

| d_safe = 0 | x1 | x2 | x3 | reverse |
|---|---|---|---|---|
| Botst met voetganger: MPPI-CV / oracle | 4 / 4 | 2 / 0 | 2 / 0 | 10 / 3 |
| Ontmoetingen per run: MPPI-CV / oracle | 2,2 / 2,2 | 2,0 / 2,0 | 1,2 / 1,4 | 1,2 / 2,4 |

- Bij x3 ontmoeten auto en voetganger elkaar duidelijk minder vaak. Een botsingspercentage dat niet stijgt van x1 naar x3 zegt dus weinig.
  Kijk daarom vooral naar het verschil tussen MPPI-CV en oracle binnen één kolom.
- Zonder marge botst MPPI ook bij x1, met perfecte voorspelling. Niet elke botsing bij d_safe = 0 komt dus door onvoorspelbaarheid.
- Bij d_safe = 0,25 m botste alleen MPPI-CV bij omkeren, 1 keer in 17 runs.

## Spelregels
1. Eén keer draaien en rapporteren wat eruit komt, ook als het de verwachting tegenspreekt.
2. Niet samenvoegen met de 100 seeds van E1 en E2: daar kwam het idee vandaan.
3. Geen instellingen, seeds of hoofdtoets meer veranderen na de start. Onderbreken en hervatten mag.
4. 0 botsingen op 400 runs betekent niet dat de kans 0 is: de bovengrens van het 95%-interval is dan ongeveer 1%.

## Uitvoeren
```bash
python run_all.py --experiment e3 --quick --workers 4     # rooktest op seeds 4000-4001
python run_all.py --experiment e3 --workers 4             # alles, inclusief analyse
python publish_results.py e3                              # naar eindresultaten_e3/
```
Ruwe runs staan in `results/vervolg/e3/runs.csv`: dezelfde kolommen als E1, met `param` = gedrag, `value` = d_safe en twee extra
kolommen: `met_after_change` en `d_min_after_change` (kleinste afstand ná t_s, per 0,1 s). `hit_since_switch` is bij omkeren de tijd sinds het
omkeren en is leeg bij x1. Tabellen en figuur: `analyze_e3.py`.

| Bestand | Inhoud |
|---|---|
| `tables/e3_primary` | alleen de hoofdtoets |
| `tables/e3_collisions` | alle cellen: botsingen, ongelijke paren, McNemar, passief |
| `tables/e3_overview` | alle metrics per cel, plus ontmoetingen |
| `figures/e3_collisions` | botsingen per gedrag en marge, MPPI-CV en oracle |

Code: `pedestrian.with_behaviour`, `run_all.jobs_e3`, `run_all.after_change`, `config.E3_*`.
