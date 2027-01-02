"""
world.py -- EEN SEED WORDT EEN OMGEVING
=======================================
make_world(scenario, seed) trekt alles wat per run willekeurig is: pilaren, RRT*-pad en voetgangers.
De planner komt er niet aan te pas, dus elke planner krijgt per seed precies dezelfde wereld.

  Scenario   pilaren   voetgangers   verdubbelen
  S0         -         -             -
  S1         5         -             -
  S2         5         3             -
  S3         5         3             ja, elke voetganger een keer

S1, S2 en S3 delen per seed pilaren, pad en voetgangers. Daarom worden de voetgangers ook in S1
getrokken (en daarna niet gebruikt): anders zou een omgeving die in S2 wordt afgekeurd in S1 blijven staan.

Seeds: SeedSequence(seed + poging * 10000) geeft vier losse generatoren, voor pilaren, voetgangers,
RRT* en de ruis van MPPI. Meer trekkingen in het ene onderdeel veranderen dus niets aan het andere.
"""
from dataclasses import dataclass, field
import time
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
from pedestrian import draw_pedestrians
from reference_path import ReferencePath, drivable, shortcut, smooth
from rrt_star import ObstacleMap, rrt_star, static_distance

SCENARIOS = {"S0": "alleen muren", "S1": "pilaren", "S2": "pilaren + voetgangers",
             "S3": "pilaren + voetgangers die verdubbelen"}


@dataclass
class World:
    scenario: str
    seed: int
    pillars: np.ndarray
    obstacles: ObstacleMap
    path: ReferencePath
    pedestrians: list
    redraws: int                    # aantal verworpen omgevingen
    rejected: dict = field(default_factory=dict)      # reden -> aantal
    rrt_length: float = np.nan      # [m]  lengte van het ruwe RRT*-pad
    rrt_time: float = np.nan        # [s]  rekentijd van RRT* (zonder gladstrijken)
    smooth_time: float = np.nan     # [s]  rekentijd van shortcutting en gladstrijken
    factor: float = C.PED_FACTOR    # [-]  snelheid na / voor t_switch; alleen E3 wijkt hiervan af

    @property
    def doubling(self):
        return self.scenario == "S3" and self.factor != 1


def generators(seed, attempt=0):
    """Vier onafhankelijke generatoren: pilaren, voetgangers, RRT*, MPPI-ruis."""
    children = np.random.SeedSequence(seed + attempt * C.SEED_REDRAW).spawn(4)
    return [np.random.default_rng(c) for c in children]


def mppi_seed(seed):
    return np.random.SeedSequence(seed).spawn(4)[3]


def draw_pillars(rng):
    """N_PILLARS posities, uniform over alle plekken die aan de plaatsingsregels voldoen."""
    pillars, r = [], C.PILLAR_RADIUS
    while len(pillars) < C.N_PILLARS:
        q = rng.uniform(0, C.GARAGE_SIZE, 2)
        if static_distance(q, pillars) < r + C.PILLAR_GAP:
            continue
        if min(np.linalg.norm(q - C.START[:2]), np.linalg.norm(q - C.GOAL)) < r + C.PILLAR_FREE_START:
            continue
        pillars.append(q)
    return np.array(pillars)


def make_world(scenario, seed):
    if scenario not in SCENARIOS:
        raise ValueError(f"onbekend scenario {scenario}")
    rejected = {}
    for attempt in range(C.MAX_REDRAWS):
        rng_pillars, rng_peds, rng_rrt, _ = generators(seed, attempt)
        pillars = draw_pillars(rng_pillars) if scenario != "S0" else np.zeros((0, 2))
        obstacles = ObstacleMap(pillars)
        tic = time.perf_counter()
        raw = rrt_star(obstacles, C.START[:2], C.GOAL, rng_rrt)
        rrt_time = time.perf_counter() - tic
        reason, peds = None, []
        if raw is None:
            reason = "geen pad"
        else:
            tic = time.perf_counter()
            points = smooth(shortcut(raw, obstacles, rng_rrt), obstacles, C.START[2])
            smooth_time = time.perf_counter() - tic
            if not drivable(points, obstacles):
                reason = "pad niet rijdbaar"
            else:
                path = ReferencePath(points)
                if scenario != "S0":
                    peds = draw_pedestrians(obstacles, path, rng_peds)
                    if peds is None:
                        reason = "voetgangers passen niet"
        if reason:
            rejected[reason] = rejected.get(reason, 0) + 1
            continue
        length = float(np.linalg.norm(np.diff(raw, axis=0), axis=1).sum())
        return World(scenario, seed, pillars, obstacles, path, peds if scenario in ("S2", "S3") else [],
                     attempt, rejected, length, rrt_time, smooth_time)
    raise RuntimeError(f"geen geldige omgeving voor seed {seed} na {C.MAX_REDRAWS} pogingen: {rejected}")
