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
WHEEL_RADIUS = 0.05      # [m]     wielstraal (om snelheid om te rekenen naar wieltoerental)
DELTA_MAX = 0.5          # [rad]   maximale stuurhoek (0.5 rad = 29 graden)
V_MAX = 0.8              # [m/s]   maximale snelheid (minimaal is 0: niet achteruit)
A_MIN = -2.0             # [m/s^2] maximaal remmen
A_MAX = 1.0              # [m/s^2] maximaal gas geven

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

# =============================================================================
# 5. VOETGANGER
# =============================================================================
# Loopt over een rechte lijn van PED_START naar PED_END (stippellijn in Fig. 1)
# en blijft aan het eind staan. Stap 4: gedrag stop / reverse / accelerate.
PED_START = np.array([0.30, 0.03]) * _F      # beginpunt (fracties -> meters)
PED_END = np.array([0.97, 0.69]) * _F        # eindpunt
PED_SPEED = 0.3                              # [m/s] loopsnelheid
PED_RADIUS = 0.2                             # [m]   straal van de voetganger (cilinder)

# =============================================================================
# 6. MPPI  (stap 3: wordt gebruikt in mppi.py)
# =============================================================================
K = 500                  # [-] aantal gesamplede inputreeksen per stap (meer = beter, maar trager)
N = 25                   # [-] horizon in stappen (N * DT = 2.5 s vooruit kijken)
LAMBDA = 1.0             # [-] temperatuur: klein = kies vooral de allerbeste rollout,
                         #     groot = middel over veel rollouts (gladder, minder scherp)
