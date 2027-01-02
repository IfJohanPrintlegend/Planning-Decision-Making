# Voorbeeldruns met bevindingen

Runs uit E1 en E2, precies nagespeeld: uitkomst, eindtijd en d_min zijn gelijk aan `eindresultaten/*/runs.csv`. Opnieuw maken met
`python examples.py` (heeft `results/` nodig). Van elk voorbeeld is er een PDF (verslag), PNG en GIF (presentatie).

**Keuze van de runs.** Steeds de laagste seed die het verschijnsel laat zien; voorbeeld 1 is de run met de travel time het dichtst bij
de mediaan. Een voorbeeld bewijst niets: gebruik de aantallen uit alle runs. Dit zijn bevindingen als input, geen verslagtekst.

In de figuren: stippellijn = RRT\*-pad, rood = voetganger, ster = snelheid verdubbelt, groene of rode auto = einde van de run.
In de video's: oranje = voorspelling, blauwe punten = plan. Ze spelen 2× versneld, of 4× als een run langer dan 30 s duurt.

| Voorbeeld | Wat je ziet | Hoe vaak, in alle runs |
|---|---|---|
| `1_geslaagd_S3` | MPPI-CV, seed 21: passeert drie voetgangers, doel na 23,0 s | MPPI-CV slaagt in S3 in 91 van de 100 runs |
| `2_mppi_geslaagd_dwa_niet_S3` | Seed 6: MPPI haalt het doel, DWA strandt na de middelste muur, voor een pilaar | S3: 12 seeds alleen MPPI, 2 seeds alleen DWA (p = 0,013) |
| `3_geen_marge_S3` | Seed 25: zonder marge botst MPPI-CV 0,4 s na het verdubbelen. De oracle niet, en MPPI-CV met 0,5 m marge ook niet | d_safe = 0: MPPI-CV botst 6×, de oracle 2×. Alleen CV 5×, alleen oracle 1× (p = 0,22) |
| `4_mppi_mislukt_S1` | Seed 12 (timeout) en seed 35 (pilaar geraakt), zonder voetgangers | S1: 5 timeouts en 3 botsingen in 100 runs |
| `5_lambda_te_hoog_S3` | Seed 0: met λ = 3 blijft de auto staan | λ = 3: 98 timeouts in 100 runs |
| `6_horizon_te_kort_S3` | Seed 4: met N = 10 staat de auto stil en loopt de voetganger tegen hem aan | N = 10: 45 timeouts en 14 botsingen met voetgangers, waarvan 13 passief |
| `7_waar_gaat_het_mis_E1` | Eindpunt van elke mislukte run in E1 | MPPI-CV 26 en DWA-CV 54 van de 400 |

## Bevindingen
1. **Vrijwel alle mislukkingen in E1 gebeuren op één plek: de bocht om de middelste muur.** 21 van de 26 bij MPPI-CV en 50 van de 54 bij DWA-CV
   eindigen tussen 27% en 38% van de route. Ze komen ook zonder voetgangers voor (S1) en nooit zonder pilaren (S0).
2. **Alle 6 botsingen van MPPI-CV zonder marge vielen binnen 0,9 s ná het verdubbelen.** Bij 5 van de 6 seeds haalde de oracle het doel.
   Dat past bij een voorspelfout, maar 5 tegen 1 is te weinig voor een statistisch aangetoond verschil in botsingen.
3. **Vanaf 0,25 m marge botste MPPI-CV niet meer met voetgangers** (0 van 100 per waarde; de echte kans kan nog tot ongeveer 4% zijn).
4. **MPPI en DWA mislukken anders.** DWA strandt altijd (54 timeouts, 0 botsingen). MPPI strandt 15 keer en raakt 11 keer een muur of pilaar.
5. **Een te hoge λ of te korte horizon is schadelijker dan een onvoorspelbare voetganger.** S3 haalt 91% met de standaardinstelling,
   2% met λ = 3 en 39% met N = 10. Die waarden zijn wel bewust extreem gekozen.

## Voorzichtig mee zijn
- De auto kan niet achteruit. Hoeveel mislukkingen daardoor komen, is niet getest.
- De DWA-horizon lag bij het afstellen aan de rand van het zoekgebied; DWA kan beter zijn dan hier.
- S1, S2 en S3 delen per seed dezelfde pilaren. Een lastige omgeving telt dus tot drie keer mee in bevinding 1 en 4: het gaat om 16
  verschillende seeds bij MPPI-CV.
