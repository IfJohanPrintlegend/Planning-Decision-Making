"""
config.py -- ALLE INSTELLINGEN VAN HET PROJECT
==============================================
Wil je iets aanpassen (snelheid voetganger, route, garage, MPPI)? Doe het HIER.
De andere bestanden lezen hun getallen uit dit bestand, dus je hoeft daar
niets te veranderen.

Coördinaten: x naar rechts, y naar boven, (0, 0) = linksonder in de garage.
Hoeken in radialen: 0 = naar rechts (+x), pi/2 = naar boven (+y).
Posities in de garage staan als FRACTIE (0..1) van de garagegrootte:
(0.5, 0.5) is het midden, (1, 1) de hoek rechtsboven. Zo schaalt alles mee
als je GARAGE_SIZE verandert.
"""
import numpy as np

# =============================================================================
# 1. TIJD
# =============================================================================
DT = 0.1                 # [s]  regelstap: elke DT plant MPPI opnieuw en rijdt de auto DT verder
SIM_SUBSTEPS = 24        # [-]  PyBullet rekent intern met DT / SIM_SUBSTEPS (nauwkeuriger physics)
T_MAX = 40.0             # [s]  na deze tijd stopt een run ('timeout') als het doel niet bereikt is

# =============================================================================
# 2. AUTO  (racecar.urdf uit pybullet_data: schaalmodel, ca. 46 x 30 cm)
# =============================================================================
L = 0.325                # [m]     wielbasis = afstand achteras-vooras (gebruikt in het bicycle model)
WHEEL_RADIUS = 0.0508    # [m]     effectieve rolstraal, gekalibreerd met een rechte rit in PyBullet
TRACK = 0.245            # [m]     spoorbreedte (afstand tussen linker- en rechterwiel, uit de URDF)
DELTA_MAX = 0.5          # [rad]   maximale stuurhoek (0.5 rad = 29 graden)
V_MAX = 0.8              # [m/s]   maximale snelheid (minimaal is 0: niet achteruit)
A_MIN = -2.0             # [m/s^2] maximaal remmen
A_MAX = 1.0              # [m/s^2] maximaal gas geven
# Omtrek (footprint) van de auto als rechthoek t.o.v. het midden van de achteras.
# Omvat alle botsingsvormen van de URDF (wielen, lidar, camera).
CAR_REAR = -0.052        # [m]     achterkant (x in autoframe)
CAR_FRONT = 0.406        # [m]     voorkant
CAR_HALF_WIDTH = 0.147   # [m]     halve breedte

# =============================================================================
# 3. GARAGE  (indeling zoals Fig. 1 van het rapport)
# =============================================================================
GARAGE_SIZE = 8.0        # [m] lengte = breedte van de vierkante garage. Groter = ruimer.
WALL_T = 0.1             # [m] muurdikte
WALL_H = 0.5             # [m] muurhoogte (alleen voor de 3D-weergave)
_F = GARAGE_SIZE         # hulpvariabele: fractie * _F = meters

# Binnenmuren als lijnstuk van (x0, y0) naar (x1, y1), in fracties.
# Muur erbij? Voeg een regel toe. Muur weg? Zet er een # voor.
WALLS_FRAC = [
    # (x0,   y0,   x1,   y1)
    (0.27, 0.00, 0.27, 0.25),     # verticaal muurtje onderin (rechterkant startvak)
    (0.00, 0.39, 0.46, 0.39),     # horizontale muur links (bovenkant startvak)
    (0.22, 0.71, 1.00, 0.71),     # horizontale muur boven het middengebied
    (0.22, 0.60, 0.22, 0.71),     # kort verticaal stukje aan die muur
    (0.58, 0.88, 0.58, 1.00),     # verticaal muurtje bovenin
]
WALLS = [tuple(v * _F for v in w) for w in WALLS_FRAC]       # zelfde muren in meters (niet aanpassen)

# Pilaren (statische obstakels): middelpunt (x, y) in fracties
PILLARS_FRAC = [
    (0.30, 0.77),                 # bovenste strook
    (0.47, 0.335),                # bij het einde van de muur links-midden
    (0.86, 0.155),                # rechtsonder
]
PILLARS = np.array(PILLARS_FRAC) * _F                        # in meters (niet aanpassen)
PILLAR_RADIUS = 0.2               # [m] straal van elke pilaar

# Start en doel van de auto
START = np.array([0.07 * _F, 0.08 * _F, np.pi / 2])   # (x [m], y [m], theta [rad]); pi/2 = wijst omhoog
GOAL = np.array([0.93, 0.93]) * _F                     # middelpunt doelgebied [m]
GOAL_TOL = 0.35                                        # [m] auto is 'aangekomen' binnen deze straal

# =============================================================================
# 4. REFERENTIEPAD VAN DE AUTO  (stap 2: wordt straks door MPPI gevolgd)
# =============================================================================
# Waypoints (x, y) in fracties, van start naar doel. Grijze stippellijn in de plot.
# Route aanpassen = punten verschuiven/toevoegen. Check met: python plots.py
REF_WAYPOINTS_FRAC = [
    (0.07, 0.08), (0.09, 0.26), (0.17, 0.32),               # startvak uit, naar rechts
    (0.33, 0.31), (0.40, 0.22), (0.55, 0.22),               # onder de middelste pilaar door
    (0.65, 0.30), (0.70, 0.45), (0.62, 0.55),               # omhoog het middengebied in (kruist voetganger)
    (0.35, 0.55), (0.14, 0.56),                             # naar links door het middengebied
    (0.09, 0.66), (0.13, 0.79), (0.24, 0.85),               # links omhoog naar de bovenste strook
    (0.50, 0.85), (0.66, 0.82), (0.80, 0.89), (0.93, 0.93), # naar rechts naar het doel
]
REF_WAYPOINTS = np.array(REF_WAYPOINTS_FRAC) * _F            # in meters (niet aanpassen)

PATH_SMOOTHING = 3       # [-] aantal keer hoeken afsnijden (Chaikin); 0 = scherpe hoeken
PATH_DS = 0.05           # [m] afstand tussen punten op het gladde pad

# =============================================================================
# 5. VOETGANGER
# =============================================================================
# Loopt over een rechte lijn van PED_START naar PED_END (stippellijn in Fig. 1).
PED_START = np.array([0.30, 0.03]) * _F      # beginpunt (fracties -> meters)
PED_END = np.array([0.97, 0.69]) * _F        # eindpunt
PED_SPEED = 0.5                              # [m/s] standaard loopsnelheid (rapport: 0.5-1.0)
PED_SPEEDS = (0.5, 1.0)                      # [m/s] nominale snelheden in de experimenten (rapport)
PED_RADIUS = 0.2                             # [m]   straal van de voetganger (cilinder)

# Randomisatie (alles wordt per seed getrokken in pedestrian.make_scenario)
PED_SPEED_SPREAD = 0.1        # [-]  snelheid = nominaal * U(1 - spread, 1 + spread)
PED_START_RANGE = (0.3, 0.7)  # [m]  startpunt ligt U(...) voorbij PED_START (0.3 = net vrij van het muurtje)
PED_END_GAP = 0.4             # [m]  stopt zover voor PED_END, anders staat hij half in de muur
PED_LATERAL_SPREAD = 0.25     # [m]  de hele looplijn schuift U(-spread, spread) opzij
PED_MEET_TIME = 8.4           # [s]  moment waarop een ongehinderde auto het kruispunt bereikt
PED_MEET_SPREAD = 0.75        # [s]  de voetganger is daar op PED_MEET_TIME + U(-spread, spread)
PED_MEET_S = 4.30             # [m]  afstand van PED_START tot het kruispunt met het autopad
PED_SWITCH_WINDOW = (0.0, 1.5)  # [s] gedrag verandert U(...) seconden voor aankomst op het kruispunt
PED_ACC_FACTOR = 1.5          # [-]  S4: eindsnelheid / beginsnelheid
PED_ACC_TIME = 1.0            # [s]  S4: duur van het versnellen
PED_PAUSE = (0.5, 2.0)        # [s]  S5: duur van de aarzeling voordat de voetganger verder loopt

# Meetruis op de voetganger (standaard uit; aan met --noise). De oracle heeft hier geen last van.
NOISE_POS = 0.05              # [m]    standaardafwijking per as
NOISE_VEL = 0.15              # [m/s]  standaardafwijking per as

# =============================================================================
# 6. KOSTENFUNCTIE  (gedeeld door MPPI en DWA, zie costs.py en docs/)
# =============================================================================
W_PROGRESS = 20.0        # [1/m]   beloning per meter vooruitgang langs het pad
W_LATERAL = 1.0          # [1/m^2] straf op dwarsafwijking e_lat^2
W_PED = 200.0            # [1/m^2] straf op binnendringen van de veiligheidsmarge
C_COLL = 1000.0          # [-]     straf per tijdstap in botsing
D_SAFE = 0.3             # [m]     veiligheidsmarge rond de voetganger (experiment E3)
STATIC_MARGIN = 0.03     # [m]     extra ruimte tot muren/pilaren (modelfout + rasterfout)
N_CIRCLES = 3            # [-]     aantal cirkels waarmee de planner de auto benadert

# =============================================================================
# 7. PLANNERS
# =============================================================================
K = 500                  # [-] aantal gesamplede inputreeksen per stap (meer = beter, maar trager)
N = 25                   # [-] horizon in stappen (N * DT = 2.5 s vooruit kijken)
LAMBDA = 2.0             # [-] temperatuur: klein = kies vooral de allerbeste rollout,
                         #     groot = middel over veel rollouts (gladder, minder scherp)
ALPHA = 0.98             # [-] 0 = basisverdeling P rond u = 0, 1 = P rond het huidige plan (Williams: gamma = lambda (1 - alpha))
SIGMA_A = 1.2            # [m/s^2] standaardafwijking ruis op a     (Sigma = diag(sigma^2))
SIGMA_DELTA = 0.25       # [rad]   standaardafwijking ruis op delta

DWA_N_SPEED = 10         # [-] DWA: aantal doelsnelheden        (10 x 50 = 500 kandidaten,
DWA_N_STEER = 50         # [-] DWA: aantal stuurhoeken           net zoveel als K)
DWA_N = 15               # [-] DWA: horizon in stappen

# =============================================================================
# 8. EVALUATIE  (blijft gelijk, ook als D_SAFE van de planner verandert)
# =============================================================================
D_EVAL = 0.2             # [m] vrije afstand auto-voetganger waaronder we een 'margin violation' tellen
