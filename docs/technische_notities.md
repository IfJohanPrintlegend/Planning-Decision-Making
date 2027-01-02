# Technische notities

Uitleg bij de code, bedoeld om zelf het verslag mee te schrijven en te verdedigen. Dit is geen verslagtekst.
Waarden komen uit `config.py`. **Waarden met een \* zijn afgesteld** op de tuning-seeds op 2 januari 2027 (§10).
Nummers als (8) verwijzen naar de vergelijkingen in het preliminary report.

## 1. Voertuigmodel: vgl. (1)–(4), (6) — `dynamics.py`
Toestand x = (x, y, θ, v), input u = (a, δ), referentiepunt is het midden van de achteras.
ẋ = v cos θ, ẏ = v sin θ, θ̇ = v tan(δ)/L, v̇ = a. Discreet: F(x, u) = x + Δt·f(x, u) (forward Euler).

| Symbool | Betekenis | Waarde |
|---|---|---|
| Δt | regelstap | 0,1 s |
| L | wielbasis | 0,325 m |
| δ, δ_max | stuurhoek, grens | \|δ\| ≤ 0,5 rad |
| v, v_max | snelheid, grens | 0 – 0,8 m/s (niet achteruit) |
| a | versnelling | −2,0 – 1,0 m/s² |
| R_min = L/tan δ_max | kleinste bochtstraal | 0,595 m |

`step` begrenst a, δ en v zelf, dus elke rollout voldoet aan de grenzen.

## 2. Uitvoering in PyBullet — `garage_env.py`
PyBullet krijgt alleen (a, δ). Wielmotoren en stuurgewrichten bewegen de auto via wrijving; zijn positie wordt
nooit direct gezet. Elk wiel rolt om hetzelfde draaipunt (Ackermann): met κ = tan(δ)/L en y = ±spoor/2 is de
wielsnelheid achter v(1 − κy), voor v·√((1 − κy)² + (Lκ)²), en de stuurhoek atan2(Lκ, 1 − κy). Eén regelstap
is 24 substappen. Voetgangers zijn cilinders die elke substap op hun voorgeschreven plek worden gezet.

**Botsing.** De carrosserie in de racecar-URDF heeft geen botsingsvorm. We voegen een blok van 0,458 × 0,294 m
toe met de omtrek van de auto. Een botsing is een contactpunt in PyBullet met afstand ≤ 0, elke substap
gecontroleerd. De vrije afstand tot een voetganger komt uit `getClosestPoints`.

## 3. Globaal pad: RRT\* — `rrt_star.py`, `reference_path.py`
Gepland wordt voor een punt (x, y); obstakels zijn opgeblazen met 0,25 m (halve autobreedte 0,147 m plus ca. 0,10 m).

1. Sample q (kans 5%: het doel), zoek de dichtstbijzijnde knoop, zet een stap van hooguit 0,6 m.
2. Kies uit de buren binnen r = 0,9 m de ouder met de laagste kosten c(ouder) + afstand.
3. Herbedraad: buren die via de nieuwe knoop korter uitkomen, krijgen hem als ouder.
4. Na 1500 samples: het goedkoopste pad dat het doel botsingsvrij bereikt. `None` als dat er niet is.

r is vast. De theorie (Karaman & Frazzoli 2011) laat r krimpen met (log n / n)^(1/2); bij een vaste r blijft RRT\*
asymptotisch optimaal maar kost elke stap meer. Bij 1500 samples is het pad dus kort, niet bewezen optimaal.

**Gladstrijken.** Eerst 300 pogingen shortcutting (twee punten recht verbinden als dat vrij is). Daarna worden de
tussenpunten verschoven met kleinste kwadraten (Levenberg–Marquardt) en gaat er een natuurlijke kubische
spline doorheen. De residuen straffen: kromming boven 1/0,75 m⁻¹, minder dan 0,10 m ruimte tussen de auto en obstakels,
verandering van kromming, ongelijke puntafstand en lengte. Start, startrichting en doel liggen vast.
**Waarom zo?** Alleen shortcutting en afronden gaf bochten die krapper zijn dan R_min, en dan strandt elke planner.

**Keuring.** Bochtstraal ≥ 0,60 m en ≥ 0,03 m ruimte voor de auto langs het hele pad. Anders: nieuwe omgeving.

`project` geeft per positie s (booglengte van de projectie op het pad, m) en e_lat (afstand dwars op het pad, m, links
positief). Er wordt alleen dicht bij de huidige s gezocht, zodat een punt niet naar een andere rijstrook springt.

## 4. Omgeving en seeds — `world.py`, `pedestrian.py`
`SeedSequence(seed + k·10000).spawn(4)` geeft vier onafhankelijke generatoren: pilaren, voetgangers, RRT\* en
MPPI-ruis (die laatste altijd met k = 0). k is het aantal eerder verworpen omgevingen. Een omgeving wordt verworpen als
RRT\* geen pad vindt, het pad niet rijdbaar is, of er geen 3 voetgangers passen. S1, S2 en S3 delen per seed alles.

Een voetganger heeft een kruispunt s_c op het pad, een richting, een snelheid v_p ~ U(0,2; 0,4) m/s en
t_ontmoet = s_c/0,8 + 0,5 + U(−1, 1) s. Hij verschijnt lopend (minstens 5 s eerder, of is er al op t = 0) en is weg aan het
eind van zijn lijn. In S3 verdubbelt v_p op t_s ~ U(verschijnen, t_ontmoet).
Door het verdubbelen is hij er eerder dan t_ontmoet: dat corrigeren we niet, zodat S2 en S3 tot t_s gelijk zijn.

## 5. Predictors: vgl. (10) — `pedestrian.py`
- **CV:** p̂(t) = p(t₀) + t·Δt·v_p(t₀), t = 1…N. Ziet alleen stap t₀.
- **Oracle:** de echte posities, inclusief verdubbelen, verschijnen en verdwijnen.

In S2 is CV gelijk aan de oracle zolang de voetganger zichtbaar is. Het enige verschil: de oracle weet ook dat iemand
over enkele seconden verschijnt of verdwijnt.

## 6. Kostenfunctie: vgl. (7)–(9) — `costs.py`, gedeeld door MPPI en DWA
S(V_k) = Σ_t J_{k,t}, met

J_{k,t} = −w_s (s(x_{k,t+1}) − s(x_{k,t})) + w_d e_lat² + Σ_i w_p max(0, r_c + r_p + d_safe − d_{i,k,t})²
 + C_coll (I_obs + Σ_i I[d_{i,k,t} < r_c + r_p])

| Symbool | Betekenis | Waarde |
|---|---|---|
| k, t, i | rollout, stap in de horizon, voetganger | – |
| w_s | gewicht op vooruitgang langs het pad | 40 m⁻¹ \* |
| w_d | gewicht op dwarsafwijking | 20 m⁻² \* |
| w_p | gewicht op binnendringen van de marge | 200 m⁻² \* |
| C_coll | straf per stap in botsing | 1000 |
| c_j, n_c, r_c | cirkels die de auto volledig bedekken: middelpunt, aantal, straal | n_c = 3, r_c = 0,166 m |
| d_{i,k,t} | min_j ‖c_j(x_{k,t+1}) − p̂_i(t+1)‖, afstand tussen **middelpunten** | – |
| r_p | straal voetganger | 0,15 m |
| d_safe | veiligheidsmarge | 0,5 m |
| I_obs | 1 als een cirkel binnen r_c + 0,03 m van een muur of pilaar komt | – |

Elke term is dimensieloos, dus S en λ ook. Verschil met (8) in het rapport: de som over meerdere voetgangers.
Botsing is een straf, geen harde grens: ook een plan dat botst kan gekozen worden als alle plannen botsen.

## 7. MPPI: vgl. (5), (11)–(14) — `mppi.py`
1. v_{k,t} = u_t + ε_{k,t}, ε ~ N(0, Σ), Σ = diag(σ_a², σ_δ²). (5)
2. Rollouts met F. (6)
3. S̃_k = S(V_k) + λ Σ_t u_tᵀ Σ⁻¹ ε_{k,t}.
4. w_k = exp(−(S̃_k − min S̃)/λ) / Σ_j exp(−(S̃_j − min S̃)/λ). (12), (13)
5. u_t ← u_t + Σ_k w_k ε_{k,t}; begrens, voer u_0 uit, schuif op (de laatste input wordt herhaald). (14)

**Stap 3** is p(V)/q(V|U) uit (12): ln(p/q) = −Σ_t (u_tᵀΣ⁻¹ε + ½u_tᵀΣ⁻¹u_t); de tweede term is voor alle k gelijk en
valt weg. Het minimum aftrekken verandert de gewichten niet, maar voorkomt dat exp() overal 0 wordt. De verwachtingen
in (13)–(14) worden geschat met K samples.

| Symbool | Betekenis | Waarde |
|---|---|---|
| K, N | aantal samples, horizon (N·Δt = 3 s) | 500, 30 |
| λ | temperatuur: klein = alleen de beste rollouts tellen | 0,3 \* |
| σ_a, σ_δ | standaardafwijking van de ruis | 1,5 m/s² \*, 0,4 rad \* |
| α (`ALPHA`) | 0 = precies de formules van het rapport; > 0 verzwakt stap 3 tot λ(1 − α) | 0 |

Met α = 0 trekt stap 3 het plan naar u = 0. Is λ te groot of Σ te klein, dan wint dat van de vooruitgang en blijft de auto staan:
in ontwikkelruns met λ = 2 en σ_δ = 0,25 strandden 8 van de 8 S1-runs. Verwacht dit ook bij de grote λ in E2.
`ess_median` is het effectieve aantal samples 1/Σw_k². In de ontwikkelruns (λ = 0,65) was dat vaak maar 1 à 2: MPPI lijkt dan op
"kies de beste sample". Dat hoort in de discussie.

## 8. Baseline: DWA — `dwa.py`
Raster van doelsnelheden × stuurhoeken (20 × 25 \* = 500 kandidaten, evenveel als K). Het venster bevat de snelheden die
binnen de horizon (20 stappen \*) haalbaar zijn. Elke kandidaat houdt zijn stuurhoek en doelsnelheid vast; de goedkoopste wint.
Model, grenzen, pad, predictor, marge en kosten zijn gelijk aan MPPI. Aanpassing t.o.v. Fox e.a. (1997): stuurhoeken in
plaats van draaisnelheden, zodat elke kandidaat voor een auto rijdbaar is. De horizon is korter en wordt apart afgesteld:
één vaste stuurhoek over 3 s is zelden een bruikbaar plan.

## 9. Metrics — `simulate.py`, `analyze.py`
Elke run heeft precies één uitkomst. Binnen één regelstap gaat een botsing voor het doel.

| Metric | Definitie |
|---|---|
| success | ‖(x, y) − g‖ ≤ ε_B = 0,35 m vóór T_max = 40 s, zonder botsing; g = (7,44; 7,44) m |
| collision (ped / static) | eerste PyBullet-contact was met een voetganger / met een muur of pilaar |
| timeout | geen botsing en het doel niet gehaald binnen T_max |
| d_min [m] | kleinste afstand tussen de auto en de rand van een voetganger, over alle substappen en voetgangers; ≤ 0 bij een botsing |
| travel time t_f [s] | tijd tot het doel, alleen bij success |
| rekentijd [ms] | wandkloktijd van voorspellen plus plannen per stap; gemiddelde en 95e percentiel per run |
| oracle gap [pp] | success rate MPPI-oracle min MPPI-CV, zelfde seeds |

**Passief of onvermijdbaar.** Twee losse kenmerken van een botsing met een voetganger:
- *passief* (`hit_passive`): de auto reed bij contact langzamer dan 0,05 m/s, dus de voetganger liep tegen hem aan;
- *planner of scenario*: ook de oracle botst op dezelfde seed met een voetganger. Dit is het scope-criterium "onvermijdbaar".
  Botst de oracle niet, dan heet de oorzaak *voorspelling*.

`e1_collision_causes` zet beide kenmerken tegen elkaar. Let op: na het eerste verschil in voorspelling rijden beide auto's
anders. De indeling toont wat perfecte kennis oplevert; het is geen bewijs van de oorzaak per botsing.

**Oracle gap per marge** (`e2_oracle_d_safe`): dezelfde vergelijking in S3 bij elke d_safe. De toets op botsingen telt alleen seeds
waarop precies één van de twee met een voetganger botst. Het zijn vijf toetsen naast elkaar; noem dat bij het bespreken van p-waarden.

**Statistiek** (`statistics_tools.py`). Wilson-interval voor percentages. Exacte McNemar: alleen seeds waarop precies één
planner slaagt tellen, p = 2·P(Bin(b + c, ½) ≤ min(b, c)). Voor d_min en t_f: 95%-bootstrap-interval (10 000 trekkingen) van de
mediaan van de verschillen per seed; t_f alleen op seeds waar beide slagen.

## 10. Afstelcriterium — `run_all.choose_best`
Tuning-seeds 1000–1019, scenario's S2 en S3, MPPI-CV en DWA-CV. Vier sets gedeelde gewichten (w_s, w_d, w_p) × zes eigen
instellingen per planner (MPPI: λ en Σ; DWA: horizon en raster) = 24 instellingen en 960 runs per planner.
1. Score = success rate over S2 en S3 samen; bij gelijkspel de kortste mediane travel time.
2. Per gewichtenset de beste score van elke planner; kies de set met het hoogste gemiddelde van die twee.
3. Binnen die set krijgt elke planner zijn eigen beste instelling.

d_safe, N en K worden niet afgesteld: dat zijn de middelpunten van E2.
