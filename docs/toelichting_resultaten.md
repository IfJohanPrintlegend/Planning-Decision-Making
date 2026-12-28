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
