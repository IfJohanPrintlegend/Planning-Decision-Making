# Keuzes bij de implementatie

Keuzes waar de scope niets of niet alles zei. **A** = goedgekeurd door de groep op 2 januari 2027, **B** = zelf gekozen tijdens het
bouwen: lees deze na. Alles staat in `config.py`, tenzij anders vermeld.

## Goedgekeurd (A)
| Keuze | Reden |
|---|---|
| Claude is de basis | kosten volgen (8) zonder extra termen, DWA en parallel draaien bestonden al |
| Voetgangers verschijnen lopend, minstens 5 s voor het kruispunt, en verdwijnen aan het eind van hun lijn | wie stilstaat en ineens vertrekt, maakt CV ook in S2 fout |
| In S3 verdubbelt elke voetganger precies één keer, vóór het kruispunt, en houdt die snelheid | na het kruispunt heeft verdubbelen weinig effect |
| Een voetganger die tegen een stilstaande auto loopt telt als botsing, apart gemeld als "passief" | volgt de scope en laat het verschil zien |
| α = 0; standaard d_safe = 0,5 m, N = 30, K = 500 | precies (11)–(14); middelpunten van E2 |
| MPPI-oracle draait mee in de d_safe-reeks van E2 (uitbreiding van de scope) | bij d_safe = 0,5 botste MPPI-CV in ontwikkelruns niet; zo zien we bij welke marge voorspelfouten gevaarlijk worden |
| Definitieve resultaten gaan mee in git (wijkt af van de opdracht) | alle runs komen van één laptop, zodat de groep dezelfde getallen gebruikt. De aparte map `eindresultaten/` houdt rooktests en tussentijdse runs eruit |
| Haalt de oracle na kort afstellen geen 80% in S2, dan eerst overleg | anders meet E1 vooral de planner |

Uitkomst van die laatste controle (ontwikkelruns, seeds 1020–1049, **geen resultaat voor het verslag**): MPPI-oracle haalde 27 van
de 30 runs in S2.

## Zelf gekozen (B)
| Keuze | Reden |
|---|---|
| Een omgeving wordt ook verworpen als het pad niet rijdbaar is (bocht < 0,60 m of < 0,03 m ruimte), of als er geen 3 voetgangers passen | te krappe bochten lieten elke planner stranden, ook zonder voetgangers |
| S1 gebruikt dezelfde keuring als S2 en S3 | zo houden S1–S3 per seed precies dezelfde pilaren |
| Gladstrijken met kleinste kwadraten en een spline in plaats van alleen Chaikin | Chaikin houdt geen rekening met de draaicirkel |
| Route is ongeveer 15,5 m in plaats van de 21 m uit de scope | RRT\* vindt een kortere weg dan het handgemaakte pad; 4 m tussen kruispunten past nog |
| Vrije ruimte bij start en doel: 1,0 m tot de rand van een pilaar | de scope noemt geen getal |
| Hoek looplijn–pad U(50°, 130°) | vlakkere hoeken lopen het pad af in plaats van over te steken |
| Loopt door tot minstens 0,4 m na het kruispunt | het pad loopt vaak vlak langs een muur; meer ruimte is er niet |
| De looplijn blijft 0,5 m van andere delen van het pad | één ontmoeting per voetganger |
| Aankomst auto geschat als s/0,8 + 0,5 s, verschuiving U(−1, 1) s | tempo van een vrije auto. Na een eerdere ontmoeting is de auto later: kolom `encounters` laat zien hoeveel ontmoetingen er echt waren |
| Oracle kent ook verschijnen en verdwijnen | scope: "de werkelijke toekomstige trajecten" |
| Als de eerste voetganger al binnen 5 s kruist, is hij er vanaf t = 0 | eerder kan niet |
| Horizon van DWA wordt apart afgesteld (1,0 / 1,5 / 2,0 s) en is korter dan die van MPPI | een vaste stuurhoek over 3 s is zelden bruikbaar; benoem dit in het verslag |
| Gewichten van de kosten worden gezamenlijk afgesteld voor MPPI en DWA | zo blijven de kosten gelijk en telt alleen de methode |
| λ en Σ kregen nieuwe startwaarden (0,65; 1,5; 0,4), net als w_s en w_d (40; 10) | met de oude waarden en α = 0 bleef de auto staan (8 van 8 S1-runs, seeds 1000–1007) |
| Rooktest op seeds 2000–2001 | evaluatieseeds blijven ongezien tot de echte runs |
| E2 neemt de 200 standaardruns (MPPI-CV en oracle) over uit E1 | zelfde seeds, zelfde instellingen; gecontroleerd via een hash van `config.py` |
| Eén rekenthread per proces | zonder dit werden parallelle runs tientallen keren trager |

## Afstellen: uitkomst en beperking
Afgesteld op 2 januari 2027 (1920 runs, seeds 1000–1019) en daarna bevroren. Vier gekozen waarden liggen aan de rand van het
zoekgebied; Timo besloot geen extra ronde te doen. Noem dit als beperking in het verslag.

| Instelling | Gekozen | Geprobeerd |
|---|---|---|
| DWA-horizon | 20 | 10, 15, 20 |
| W_LATERAL | 20 | 5, 10, 20 |
| λ | 0,3 | 0,3; 0,65; 1,3 |
| σ_a | 1,5 | 1,0; 1,5 |

Gemiddeld over alle instellingen steeg het succes van DWA van 48% naar 69% naar 76% bij horizon 10, 15 en 20. Een langere horizon
is niet getest, dus DWA kan met een andere instelling beter zijn dan in E1. Bij λ is het verschil klein: 83% bij 0,3 en 82% bij 0,65.

## Gebruikte seeds tijdens het bouwen
1000–1007 en 1020–1049 voor ontwikkelen en startwaarden. Evaluatieseeds 0 en 1 zijn één keer gebruikt in een rooktest en de
tijdmeting gebruikt seeds 0–4; er zijn geen instellingen op gekozen. Vóór de bouw gebruikte een wegwerpscript de getallen 0–55
met een ander seed-schema, dus andere omgevingen.

## Aandachtspunt: levert S3 genoeg botsingen op?
Ontwikkelruns in S3, **geen resultaat voor het verslag**:

| Instelling | Seeds | MPPI-CV: succes, botsing met voetganger | MPPI-oracle: idem |
|---|---|---|---|
| d_safe = 0,5 (standaard) | 1020–1049 | 25/30, 0 | 26/30, 0 |
| d_safe = 0,25 | 1020–1039 | 15/20, 2 | 16/20, 0 |
| d_safe = 0 | 1020–1049 | 24/30, 2 | niet gedraaid |
| d_safe = 0,5, verdubbelen in de laatste 2 s | 1020–1039 | 16/20, 0 | 16/20, 0 |

De marge van 0,5 m vangt het verdubbelen dus vrijwel op. De overige mislukkingen zijn timeouts en botsingen met muren of pilaren,
vooral bij de bocht om de middelste muur, en daar helpt betere voorspelling niet. Daarom draait de oracle mee in de d_safe-reeks.
