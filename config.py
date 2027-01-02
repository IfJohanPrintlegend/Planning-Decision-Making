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
import os
# Eén rekenthread per proces. Zonder dit vechten parallelle runs om de processor en worden ze
# tientallen keren trager. Moet vóór de eerste import van numpy gebeuren.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")
import numpy as np                                                                # noqa: E402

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

# Pilaren (S1-S3): allemaal per seed op een willekeurige plek, zie world.py
N_PILLARS = 5                     # [-] aantal pilaren
PILLAR_RADIUS = 0.2               # [m] straal van elke pilaar
PILLAR_GAP = 0.5                  # [m] minimale vrije ruimte pilaar-muur en pilaar-pilaar
PILLAR_FREE_START = 1.0           # [m] vrije ruimte tussen de start of het doel en de rand van een pilaar

# Start en doel van de auto
START = np.array([0.07 * _F, 0.08 * _F, np.pi / 2])   # (x [m], y [m], theta [rad]); pi/2 = wijst omhoog
GOAL = np.array([0.93, 0.93]) * _F                     # middelpunt doelgebied [m]
GOAL_TOL = 0.35                                        # [m] auto is 'aangekomen' binnen deze straal

# =============================================================================
# 4. GLOBAAL PAD  (RRT*, zie rrt_star.py en reference_path.py)
# =============================================================================
RRT_ITERATIONS = 1500    # [-]  aantal samples per boom
RRT_STEP = 0.6           # [m]  maximale lengte van een nieuwe tak
RRT_RADIUS = 0.9         # [m]  straal waarbinnen ouders en herbedrading worden gezocht
RRT_GOAL_BIAS = 0.05     # [-]  kans dat het doel als sample wordt gekozen
RRT_INFLATION = 0.25     # [m]  obstakels opgeblazen: halve autobreedte (0.147) + ca. 0.10 marge
SHORTCUT_TRIES = 300     # [-]  aantal pogingen om een stuk pad recht te trekken
PATH_RMIN = 0.75         # [m]  kleinste bochtstraal waarnaar het gladstrijken streeft (auto kan 0.595)
PATH_MARGIN = 0.10       # [m]  gewenste ruimte tussen de auto op het pad en muren/pilaren
SMOOTH_CURVATURE = 6.0   # [m]  gewicht op te krappe bochten bij het gladstrijken
SMOOTH_CHANGE = 0.6      # [m]  gewicht op verandering van kromming (voorkomt slingeren)
PATH_RMIN_OK = 0.60      # [m]  pad afgekeurd (omgeving opnieuw trekken) als een bocht krapper is,
PATH_MARGIN_OK = 0.03    # [m]  of als de auto op het pad dichter bij een obstakel komt
PATH_DS = 0.05           # [m]  afstand tussen punten op het uiteindelijke pad
MAX_REDRAWS = 50         # [-]  daarna een foutmelding
SEED_REDRAW = 10000      # [-]  poging k gebruikt seed + k * SEED_REDRAW

# =============================================================================
# 5. VOETGANGERS  (S2 en S3, zie pedestrian.py)
# =============================================================================
N_PEDS = 3                    # [-]   aantal voetgangers
PED_RADIUS = 0.15             # [m]   straal (cilinder)
PED_SPEED = (0.2, 0.4)        # [m/s] loopsnelheid, uniform per voetganger
PED_ANGLE = (50.0, 130.0)     # [deg] hoek tussen looplijn en pad, uniform (90 = recht oversteken)
PED_SPACING = 4.0             # [m]   minimale afstand langs het pad tussen kruispunten
PED_S_START = 2.5             # [m]   eerste kruispunt minstens zover na de start
PED_S_END = 1.5               # [m]   laatste kruispunt minstens zover voor het doel
PED_LEAD = 5.0                # [s]   zo lang is een voetganger al zichtbaar voordat hij kruist
PED_AFTER = 0.4               # [m]   zover loopt hij minstens door na het kruispunt
PED_WALL_GAP = 0.02           # [m]   vrije ruimte tussen de voetganger en muren/pilaren op zijn lijn
PED_SINGLE_GAP = 0.5          # [m]   looplijn blijft zover van de rest van het pad: een ontmoeting per persoon
PED_MEET_SPEED = 0.8          # [m/s] tempo waarmee de aankomst van de auto wordt geschat
PED_MEET_DELAY = 0.5          # [s]   extra tijd door optrekken vanuit stilstand
PED_MEET_SPREAD = 1.0         # [s]   willekeurige verschuiving U(-spread, spread)
PED_FACTOR = 2.0              # [-]   S3: snelheid na / voor het verdubbelen

# =============================================================================
# 6. KOSTENFUNCTIE  (gedeeld door MPPI en DWA, zie costs.py en docs/)
# =============================================================================
W_PROGRESS = 40.0        # [1/m]   w_s: beloning per meter vooruitgang langs het pad
W_LATERAL = 20.0          # [1/m^2] w_d: straf op dwarsafwijking e_lat^2
W_PED = 200.0            # [1/m^2] w_p: straf op binnendringen van de veiligheidsmarge
C_COLL = 1000.0          # [-]     straf per tijdstap in botsing
D_SAFE = 0.5             # [m]     veiligheidsmarge rond voetgangers (E2)
STATIC_MARGIN = 0.03     # [m]     extra ruimte tot muren/pilaren (modelfout + rasterfout)
N_CIRCLES = 3            # [-]     aantal cirkels waarmee de planner de auto benadert

# =============================================================================
# 7. PLANNERS
# =============================================================================
K = 500                  # [-] aantal gesamplede inputreeksen per stap (E2)
N = 30                   # [-] horizon in stappen (N * DT = 3 s vooruit kijken) (E2)
LAMBDA = 0.3             # [-] temperatuur: klein = kies vooral de allerbeste rollout (E2)
ALPHA = 0.0              # [-] 0 = basisverdeling P rond u = 0, precies vgl. 11-14 van het rapport
SIGMA_A = 1.5            # [m/s^2] standaardafwijking ruis op a     (Sigma = diag(sigma^2))
SIGMA_DELTA = 0.4       # [rad]   standaardafwijking ruis op delta

DWA_N_SPEED = 20         # [-] DWA: aantal doelsnelheden        (20 x 25 = 500 kandidaten,
DWA_N_STEER = 25         # [-] DWA: aantal stuurhoeken           net zoveel als K)
DWA_N = 20               # [-] DWA: horizon in stappen

# =============================================================================
# 8. EVALUATIE  (blijft gelijk, ook als planner-instellingen veranderen)
# =============================================================================
V_PASSIVE = 0.05         # [m/s] rijdt de auto langzamer dan dit bij contact, dan heet de botsing 'passief'
ENCOUNTER_DIST = 1.0     # [m]   binnen deze vrije afstand telt een voetganger als 'ontmoet'

# =============================================================================
# 9. EXPERIMENTEN  (run_all.py)
# =============================================================================
EVAL_SEEDS = 100                          # [-] evaluatieseeds 0 .. EVAL_SEEDS-1 (E1 en E2)
TUNE_SEEDS = tuple(range(1000, 1020))     # alleen voor afstellen, nooit voor resultaten
QUICK_SEEDS = (2000, 2001)                # rooktest (--quick): los van de evaluatieseeds
TIMING_SEEDS = tuple(range(5))            # rekentijdmeting: weinig seeds, één run tegelijk

# E2: één parameter tegelijk, de standaardwaarde staat in het midden.
E2_VALUES = {
    "d_safe": (0.0, 0.25, 0.5, 0.75, 1.0),                                  # [m]
    "lam": tuple(round(f * LAMBDA, 6) for f in (0.1, 0.3, 1, 3, 10)),       # [-]
    "N": (10, 20, 30, 40, 50),                                              # [stappen]
    "K": (100, 250, 500, 1000, 2000),                                       # [-]
}

# Afstellen: elke planner krijgt evenveel instellingen (4 gedeelde gewichten x 6 eigen instellingen).
TUNE_WEIGHTS = ((40.0, 5.0, 200.0), (40.0, 10.0, 200.0), (40.0, 20.0, 200.0), (40.0, 10.0, 400.0))
#                (W_PROGRESS, W_LATERAL, W_PED), gelijk voor MPPI en DWA
TUNE_MPPI = tuple(dict(lam=lam, sigma=s) for lam in (0.3, 0.65, 1.3) for s in ((1.0, 0.4), (1.5, 0.4)))
TUNE_DWA = tuple(dict(N=n, n_speed=v, n_steer=d) for n in (10, 15, 20) for v, d in ((10, 50), (20, 25)))

# =============================================================================
# 10. VERVOLGEXPERIMENT E3  (docs/vervolgexperiment_e3.md)
# =============================================================================
E3_SEEDS = tuple(range(3000, 3400))       # nieuw, los van alle eerdere seeds (ook na opnieuw trekken)
E3_DEV_SEEDS = tuple(range(4000, 4060))   # ontwikkelen en rooktest
E3_BEHAVIOURS = {"x1": 1.0, "x2": 2.0, "x3": 3.0, "reverse": -1.0}   # factor op de snelheid vanaf t_switch
E3_D_SAFE = (0.0, 0.25)                   # [m] veiligheidsmarges
E3_REVERSE_WINDOW = 1.0                   # [s] omkeren: U(0, window) na het kruispunt
