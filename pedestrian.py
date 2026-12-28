"""
pedestrian.py -- DE VOETGANGER
==============================
  make_scenario(...)  : trekt per seed een vast, herhaalbaar scenario (gelijk voor elke planner)
  Pedestrian          : loopt het scenario af en verandert op tijd t_switch van gedrag
  predict_constant_velocity : wat de normale planner denkt dat er gebeurt
  Pedestrian.true_future    : wat er echt gebeurt (ALLEEN voor de oracle)

Gedrag:  S0 geen voetganger, S1 loopt door, S2 stopt, S3 keert om, S4 versnelt,
         S5 aarzelt (stopt even en loopt dan verder).
De voetganger reageert niet op de auto (aanname 4 van het rapport).
"""
from dataclasses import dataclass
import numpy as np
import config as C

BEHAVIOURS = {"S0": "none", "S1": "continue", "S2": "stop", "S3": "reverse", "S4": "accelerate",
              "S5": "hesitate"}
_LINE = C.PED_END - C.PED_START
LINE_LENGTH = float(np.linalg.norm(_LINE))
DIRECTION = _LINE / LINE_LENGTH


@dataclass(frozen=True)
class Scenario:
    behaviour: str          # "S0" .. "S5"
    seed: int
    nominal_speed: float    # [m/s] 0.5 of 1.0
    speed: float            # [m/s] getrokken loopsnelheid
    s_start: float          # [m]   startpunt langs de looplijn
    lateral: float          # [m]   zijwaartse verschuiving van de looplijn
    t_start: float          # [s]   tot dit moment staat de voetganger stil
    t_switch: float         # [s]   moment van gedragsverandering
    pause: float            # [s]   S5: hoe lang de voetganger blijft staan


def make_scenario(behaviour, seed, nominal_speed=C.PED_SPEED):
    """Hangt alleen af van (seed, snelheid). S1-S5 met dezelfde seed zijn dus identiek tot
    t_switch, en elke planner krijgt exact hetzelfde scenario."""
    rng = np.random.default_rng([seed, int(round(nominal_speed * 1000))])
    speed = nominal_speed * rng.uniform(1 - C.PED_SPEED_SPREAD, 1 + C.PED_SPEED_SPREAD)
    s_start = rng.uniform(0, C.PED_START_SPREAD)
    lateral = rng.uniform(-C.PED_LATERAL_SPREAD, C.PED_LATERAL_SPREAD)
    t_meet = C.PED_MEET_TIME + rng.uniform(-C.PED_MEET_SPREAD, C.PED_MEET_SPREAD)
    t_start = max(0.0, t_meet - (C.PED_MEET_S - s_start) / speed)
    t_switch = max(t_start, t_meet - rng.uniform(*C.PED_SWITCH_WINDOW))
    pause = rng.uniform(*C.PED_PAUSE)
    return Scenario(behaviour, seed, nominal_speed, speed, s_start, lateral, t_start, t_switch, pause)


class Pedestrian:
    def __init__(self, scenario):
        self.scenario = scenario
        sc, n = scenario, int(round(C.T_MAX / C.DT)) + 200      # ruim genoeg voor de oracle-horizon
        s = np.empty(n + 1)
        s[0] = sc.s_start
        for i in range(n):
            s[i + 1] = np.clip(s[i] + self._speed((i + 0.5) * C.DT) * C.DT, 0.0, LINE_LENGTH)
        normal = np.array([-DIRECTION[1], DIRECTION[0]])
        self._track = C.PED_START + s[:, None] * DIRECTION + sc.lateral * normal
        r = C.PED_RADIUS
        self._track = np.clip(self._track, r, C.GARAGE_SIZE - r)     # niet door de buitenmuur
        self._i = 0

    def _speed(self, t):
        """Snelheid langs de looplijn [m/s] op tijd t."""
        sc = self.scenario
        if t < sc.t_start:
            return 0.0
        if t < sc.t_switch or sc.behaviour == "S1":
            return sc.speed
        if sc.behaviour == "S2":
            return 0.0
        if sc.behaviour == "S3":
            return -sc.speed
        if sc.behaviour == "S5":
            return 0.0 if t < sc.t_switch + sc.pause else sc.speed
        ramp = min((t - sc.t_switch) / C.PED_ACC_TIME, 1.0)          # S4
        return sc.speed * (1 + (C.PED_ACC_FACTOR - 1) * ramp)

    @property
    def pos(self):
        return self._track[self._i].copy()

    @property
    def vel(self):
        """Gemeten snelheid: verplaatsing in de afgelopen regelstap (dus geen kennis vooraf)."""
        return (self._track[self._i] - self._track[max(self._i - 1, 0)]) / C.DT

    def update(self):
        self._i += 1

    def true_future(self, N):
        """Echte posities op de volgende N stappen. Alleen voor de oracle-planner."""
        return self._track[self._i + 1:self._i + 1 + N].copy()


def predict_constant_velocity(pos, vel, N, dt=C.DT):
    """p_hat(t) = p(t0) + t * dt * v(t0), t = 1..N  (vgl. 10 van het rapport)."""
    return pos + np.arange(1, N + 1)[:, None] * dt * vel
