# Review van het voorlopige rapport

| Waar | Probleem | Waarom het telt | In de code | Wat moet veranderen |
|---|---|---|---|---|
| IV, Environment | afmetingen staan er als "x × x m" | niet te reproduceren | 8 × 8 m, wielbasis 0,325 m | invullen, en noemen dat het een schaalauto is |
| IV, Environment | "2D Python/Numpy simulation" | klopt niet meer | PyBullet voert uit, NumPy plant | herschrijven, met de gemeten modelfout |
| II-B, aanname 3 | geen slip, stuurhoek direct bereikt | geldt alleen voor het planmodel | PyBullet heeft wrijving en gewrichten | aanname beperken tot de planner |
| II-C | voetganger 0,5–1,0 m/s heet "low"; autosnelheid ontbreekt | de auto haalt 0,8 m/s, dus de voetganger kan sneller zijn | beide snelheden, ±10% | v_max noemen en deze keuze verdedigen |
| II-C | "vier gedragingen" zonder parameters | versnellen is niet gedefinieerd | S4: ×1,5 in 1 s | getallen noemen, en S5 als die in het rapport komt |
| (8) | s, e_lat en I_obs hebben geen formule | feedbackpunt 1 | notities §3 | definities overnemen in eigen woorden |
| (8)–(9) | r_c, c_j en n_c nergens uitgelegd | d is een afstand tussen middelpunten, niet de vrije afstand | drie bedekkende cirkels | uitleggen |
| (8) | gewichten zonder waarde of eenheid | niet te reproduceren | tabel in notities §3 | tabel opnemen |
| (11)–(14) | geldt voor basisverdeling N(0, Σ) | wij gebruiken α = 0,98 | `mppi.py` | γ = λ(1 − α) noemen en motiveren |
| (12)–(14) | verwachtingen, geen eindige som | wat er berekend wordt staat er niet | gewichten w_k over K samples | de steekproefvorm toevoegen |
| III-A, tekst | "S(W_k)" en "all weight count up to one" | W_k bestaat niet; bedoeld zijn de gewichten w_k | – | corrigeren |
| III-D | MPPI "selects the input as the cost-weighted average" | de weging is exponentieel | – | preciezer formuleren |
| notatie | v is snelheid én gesampelde input; w is gewicht én waypoint; N is horizon én aantal waypoints; p is positie én dichtheid | verwarrend | – | aparte symbolen kiezen |
| III-B / IV | d_safe heet later d_clearance; III-B verwijst naar E2 | twee namen voor één parameter | overal `d_safe`, experiment E3 | één naam |
| IV, Metrics | "safety margin" als metric | dat is een instelling, geen uitkomst | min. vrije afstand, los van d_safe | vervangen |
| IV, Metrics | reistijd zonder afspraak over mislukte runs | vertekent de vergelijking | gepaard, alleen als beide slagen | definitie noemen |
| IV, E1 | botsing "caused by the prediction or by the planner" | de oracle toont wat perfecte informatie oplevert, geen oorzaak per botsing | E5 | voorzichtiger formuleren |
| Titel | titel noemt "Dynamic Pedestrian", de vraag "unpredictability" | – | – | gelijktrekken als jullie dat willen |

**De 340 runs kloppen** voor E1 zoals toen beschreven: 4 gedragingen × 2 snelheden × 20 seeds × 2
voorspellers = 320, plus 20 voor S0 (geen snelheid, geen oracle). De huidige opzet is anders;
`python run_experiments.py --count` geeft het actuele aantal.

**Past de auto door de garage?** Ja. R_min = 0,595 m. Het gladde pad is op één plek krapper (0,53 m rond
s = 12,5 m), dus daar wijkt de auto iets af. De drie bedekkende cirkels houden langs het pad minstens
0,08 m vrij van muren en pilaren.
