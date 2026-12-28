# Technische notities

Uitleg bij de code, bedoeld om zelf het rapport mee te schrijven en te verdedigen. Geen rapporttekst.

## 1. Voertuigmodel
Toestand x = (x, y, θ, v), input u = (a, δ), referentiepunt = midden achteras.
ẋ = v cos θ, ẏ = v sin θ, θ̇ = v tan(δ)/L, v̇ = a. Discreet: forward Euler met Δt = 0,1 s.

| Symbool | Betekenis | Waarde |
|---|---|---|
| L | wielbasis | 0,325 m |
| δ_max | grootste stuurhoek | 0,5 rad |
| v | snelheid | 0 – 0,8 m/s |
| a | versnelling | −2,0 – 1,0 m/s² |
| R_min = L/tan δ_max | kleinste draaicirkel | 0,595 m |

`dynamics.step` begrenst a, δ en v zelf, dus ook elke rollout voldoet aan de grenzen.

## 2. Uitvoering in PyBullet
PyBullet krijgt per regelstap alleen de gekozen (a, δ). Wielmotoren en stuurgewrichten bewegen de auto
via wrijving met de vloer; de positie wordt nooit direct gezet. De **voetganger** wordt wel gezet
(vloeiend, elke substap): die is een voorgeschreven obstakel.

**Gevonden fout op `main`.** Alle vier de wielen kregen dezelfde snelheid en beide voorwielen dezelfde
hoek. In een bocht slipt de auto dan. Gemeten draaicirkel bij v = 0,8 m/s:

| δ [rad] | bicycle model | `main` | met Ackermann + differentieel |
|---|---|---|---|
| 0,1 | 3,24 m | 4,52 m | 3,31 m |
| 0,3 | 1,05 m | 1,33 m | 1,06 m |
| 0,5 | 0,595 m | 0,838 m | 0,604 m |

`wheel_commands` laat alle wielen om hetzelfde draaipunt rollen: met κ = tan(δ)/L en y = ±spoor/2 is de
wielsnelheid achter v(1 − κy) en voor v·√((1 − κy)² + (Lκ)²), en de stuurhoek atan2(Lκ, 1 − κy).

**Resterend verschil model–PyBullet** (vanaf stilstand, tenzij anders vermeld):

| Proef | Grootste positiefout |
|---|---|
| optrekken, rijden, remmen (4 s) | 0,044 m |
| volle stuurhoek, 2,5 s | 0,098 m |
| willekeurige inputs over één horizon (20 keer, 2,5 s) | mediaan 0,043 m, max 0,098 m |

De remweg vanaf 0,8 m/s is 0,16 m in PyBullet, gelijk aan v²/2a. Forward Euler voorspelt 0,20 m, omdat
de positie met de snelheid aan het begin van de stap wordt bijgewerkt. Het model is bij remmen dus iets
voorzichtig. Omdat elke 0,1 s opnieuw gepland wordt, stapelt de fout niet op.

De carrosserie in de racecar-URDF heeft **geen botsingsvorm**, alleen de wielen, lidar en camera. Daarom
meten we met een rechthoek van 0,458 × 0,294 m die al die vormen omvat (getest).

## 3. Kostenfunctie (`costs.py`)
S_k = Σ_t [ −w_s (s_{t+1} − s_t) + w_d e_lat² + w_p max(0, d_safe − gap)² + C_coll (I_obs + I[gap < 0]) ]

| Symbool | Betekenis | Waarde |
|---|---|---|
| s | booglengte [m] van de projectie van de achteras op het pad | – |
| e_lat | dwarsafstand [m] van de achteras tot het pad, links positief | – |
| c_j, n_c, r_c | cirkels die de rechthoek van de auto volledig bedekken: middelpunten, aantal, straal | n_c = 3, r_c = 0,166 m |
| p̂(t) | voorspelde positie voetganger, p(t₀) + tΔt·ṗ(t₀) | – |
| d_{k,t} | min_j ‖c_j − p̂‖, afstand tussen **middelpunten** [m] | – |
| gap | d_{k,t} − r_c − r_p, geschatte vrije afstand [m] | r_p = 0,2 m |
| d_safe | veiligheidsmarge [m] | 0,3 |
| I_obs | 1 als een cirkel binnen r_c + 0,03 m van een muur of pilaar komt | – |
| w_s, w_d, w_p, C_coll | gewichten [1/m], [1/m²], [1/m²], [–] | 20, 1, 200, 1000 |

Elke term is dimensieloos, dus S en λ ook. In deze vorm is max(0, d_safe − gap) hetzelfde als
max(0, r_c + r_p + d_safe − d) uit vgl. 8. De cirkels steken aan de zijkant 1,9 cm buiten de rechthoek:
de planner is iets voorzichtiger dan de echte omtrek. Botsing is een straf, geen harde grens.

s wordt alleen gezocht in een venster rond de huidige voortgang. Het pad slingert, en zonder venster zou
een punt op een andere rijstrook geprojecteerd kunnen worden.

## 4. MPPI (`mppi.py`)
1. ε_{k,t} ~ N(0, Σ), v_{k,t} = u_t + ε_{k,t}, met Σ = diag(σ_a², σ_δ²).
2. Rollouts met het bicycle model.
3. S̃_k = S_k + γ Σ_t u_tᵀ Σ⁻¹ ε_{k,t}, met γ = λ(1 − α).
4. w_k = exp(−(S̃_k − min S̃)/λ) / Σ_j exp(−(S̃_j − min S̃)/λ).
5. u_t ← u_t + Σ_k w_k ε_{k,t}, begrenzen, u_0 uitvoeren, reeks opschuiven.

**Waar komt stap 3 vandaan?** Uit p(V)/q(V|U) in vgl. 12: met P = N(0, Σ) en Q = N(u, Σ) is
ln(p/q) = −Σ(u_tᵀΣ⁻¹ε + ½u_tᵀΣ⁻¹u_t). De tweede term is voor alle k gelijk en valt weg.
Het minimum aftrekken verandert de gewichten niet, maar voorkomt dat exp() overal 0 wordt.

**Waarom α = 0,98?** Met α = 0 (de vorm in het voorlopige rapport) trekt de correctie het plan naar u = 0.
Na een uitwijking bleef de auto dan soms stilstaan: volle stuurhoek kost ongeveer ½·25·(0,5/0,25)²·λ = 50λ,
meer dan de vooruitgang oplevert. In onze afstelruns gaf dat timeouts. α ∈ [0, 1] is de afzwakking uit
Williams: de basisverdeling ligt dan rond αu in plaats van rond 0.
**Vermeld dit in het rapport; vgl. 11–14 gelden letterlijk alleen voor α = 0.**

λ (temperatuur, 2,0): klein = alleen de beste rollout telt, groot = gewoon gemiddelde. `ess_median` in de
CSV is het effectieve aantal samples 1/Σw_k². Bij een te kleine λ zakt dat naar 1–2, en dan is het in
feite "kies de beste sample" en geen MPPI meer. Σ bepaalt hoe ver om het huidige plan wordt gezocht:
σ_a = 1,2 m/s², σ_δ = 0,25 rad.

## 5. Baseline: DWA (`dwa.py`)
Raster van 10 doelsnelheden × 50 stuurhoeken = 500 kandidaten, evenveel als K. Elke kandidaat houdt één
stuurhoek en doelsnelheid vast; de goedkoopste wint. Zelfde model, grenzen, pad, voorspelling en
kostenfunctie als MPPI, dus E1 vergelijkt alleen de **zoekmethode**. Verschil: de horizon is 1,5 s
(MPPI 2,5 s). Op de dev-seeds gaf 1,0 s timeouts en gaven 2,0 en 2,5 s vaker een te kleine marge.
Omdat DWA minder stappen doorrekent, is een gelijk aantal kandidaten geen gelijke rekentijd.

## 6. Scenario's
Per seed trekken we: snelheid (nominaal 0,5 of 1,0 m/s, ±10%), startpunt, zijwaartse verschuiving van de
looplijn (±0,25 m), aankomstmoment op het kruispunt (8,4 ± 0,75 s), moment van gedragsverandering
(0–1,5 s voor aankomst) en pauzeduur (S5). S1–S5 met dezelfde seed zijn identiek tot dat moment.
De voetganger staat eerst stil, zodat hij de auto op tijd ontmoet. 8,4 s is de gemeten aankomsttijd
van een auto zonder voetganger; zonder die afstemming kruisten ze elkaar nauwelijks.

De planner krijgt (toestand, voorspelling). De voorspelling volgt uit de gemeten positie en de
verplaatsing in de afgelopen stap. Een test controleert dat S1 en S3 tot de verandering dezelfde
voorspelling geven. Alleen de oracle krijgt de echte toekomst.
Meetruis (`--noise`): σ = 0,05 m op positie, 0,15 m/s op snelheid, per seed gelijk voor alle planners.

## 7. Metrics
Per run geldt precies één uitkomst; de run stopt bij de eerste gebeurtenis.

| Metric | Definitie |
|---|---|
| botsing voetganger | vrije afstand rechthoek–schijf ≤ 0 in een substap (24 per 0,1 s) |
| botsing muur | vrije afstand rechthoek–muur/pilaar ≤ 0 in een substap |
| succes | achteras binnen 0,35 m van het doel, zonder eerdere botsing |
| timeout | na 40 s geen van bovenstaande |
| min. vrije afstand | kleinste afstand tussen de **omtrekken** van auto en voetganger over de run |
| margeschending | min. vrije afstand < 0,2 m; vast, los van d_safe |
| reistijd | tijd tot het doel, alleen voor geslaagde runs |
| rekentijd | tijd van `plan()`, zonder simulatie en weergave; vergelijken met experiment TIMING |
| voorspelfout | gemiddelde afstand tussen voorspelde en echte positie over de horizon |
| impact_speed | snelheid van de auto bij een botsing met de voetganger |

Percentages hebben een 95%-Wilson-interval. E1 is gepaard: gebruik de McNemar-toets en vergelijk reistijd
alleen op scenario's die beide planners halen. De planners zijn afgesteld op seeds 1000–1003; de
experimenten gebruiken seeds 0–19. Seed 0 is tijdens het opsporen van fouten wel bekeken.

## 8. Resultaten
E3–E5 lopen nog; de resultaten volgen.
