"""
pedestrian.py -- DE VOETGANGERS EN DE PREDICTORS
================================================
  draw_pedestrians(...)   : trekt per seed 3 voetgangers die het RRT*-pad kruisen
  Pedestrian              : de echte baan van één voetganger (S2: constante snelheid, S3: verdubbelt)
  ConstantVelocity        : predictor die alleen de huidige positie en snelheid kent
  Oracle                  : predictor die de echte toekomst kent (alleen voor de analyse)

Een voetganger verschijnt lopend aan het begin van zijn lijn en is weg aan het eind ervan. Hij staat
dus nooit stil: dat zou de constant-velocity-voorspelling ook in S2 fout maken.
Voetgangers reageren niet op de auto.
"""
from dataclasses import dataclass, replace
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np


@dataclass(frozen=True)
class Pedestrian:
    s_cross: float          # [m]   plaats van het kruispunt langs het referentiepad
    cross: tuple            # [m]   kruispunt (x, y)
    direction: tuple        # [-]   looprichting (eenheidsvector)
    speed: float            # [m/s] loopsnelheid (voor het verdubbelen)
    before: float           # [m]   afstand van beginpunt tot kruispunt
    after: float            # [m]   afstand van kruispunt tot eindpunt
    t_meet: float           # [s]   aankomst op het kruispunt zonder verdubbeling
    t_switch: float         # [s]   moment van verdubbelen (alleen gebruikt in S3)

    @property
    def t_start(self):
        return self.t_meet - self.before / self.speed

    def state(self, t, doubling, factor=C.PED_FACTOR):
        """(positie, snelheid) op tijden t (array); NaN als de voetganger er niet is.
        doubling: vanaf t_switch is de snelheid factor keer zo groot (E3: ook 3, of -1 = omkeren)."""
        t = np.asarray(t, float)
        walked = self.speed * (t - self.t_start)
        speed = np.full(t.shape, self.speed)
        if doubling:
            extra = (factor - 1) * self.speed
            walked = walked + extra * np.maximum(t - self.t_switch, 0)
            speed = speed + extra * (t >= self.t_switch)
        d = np.asarray(self.direction)
        pos = np.asarray(self.cross) + (walked - self.before)[..., None] * d
        gone = (walked < -1e-9) | (walked > self.before + self.after)
        pos[gone] = np.nan
        return pos, np.where(gone, np.nan, speed)[..., None] * d


def _free_length(obstacles, path, s_cross, x, directions):
    """Hoe ver kan een voetganger vanaf x lopen zonder een muur of pilaar te raken of bij een ander
    deel van het pad te komen? directions: (M, 2), geeft (M,) in meters."""
    r = np.arange(0.0, 6.0, 0.05)
    line = x + r[:, None] * directions[:, None]
    ok = obstacles.distance(line) > C.PED_RADIUS + C.PED_WALL_GAP
    other = path.xy[np.abs(path.s - s_cross) > 2 * C.PED_SINGLE_GAP][::3]
    d2 = (line ** 2).sum(-1)[..., None] - 2 * line @ other.T + (other ** 2).sum(1)
    ok &= d2.min(-1) > C.PED_SINGLE_GAP ** 2
    return np.where(ok.all(1), r[-1], r[np.argmin(ok, axis=1)] - 0.05)


def crossing_lines(obstacles, path, rng, ds=0.2, n_angles=16):
    """Alle mogelijke looplijnen: rijen (s, x, y, dx, dy, before, after), op een raster met een
    willekeurige verschuiving langs het pad en in de hoek."""
    lo, hi = C.PED_ANGLE
    rows = []
    for s_cross in np.arange(C.PED_S_START + rng.uniform(0, ds), path.length - C.PED_S_END, ds):
        i = min(int(np.searchsorted(path.s, s_cross)), len(path.s) - 1)
        angles = np.deg2rad(lo + (hi - lo) * (np.arange(n_angles) + rng.uniform()) / n_angles)
        angles = np.arctan2(*path.tangent[i][::-1]) + np.r_[angles, -angles]      # van links en van rechts
        d = np.column_stack([np.cos(angles), np.sin(angles)])
        before = _free_length(obstacles, path, path.s[i], path.xy[i], -d)
        after = _free_length(obstacles, path, path.s[i], path.xy[i], d)
        rows.append(np.column_stack([np.full(len(d), path.s[i]), np.tile(path.xy[i], (len(d), 1)), d, before, after]))
    return np.vstack(rows)


def draw_pedestrians(obstacles, path, rng, tries=2000):
    """Trek N_PEDS voetgangers, of None als dat op dit pad niet lukt (dan: nieuwe omgeving)."""
    n = C.N_PEDS
    speeds = rng.uniform(*C.PED_SPEED, n)        # eerst, zodat de plek de snelheid niet beïnvloedt
    shifts = rng.uniform(-C.PED_MEET_SPREAD, C.PED_MEET_SPREAD, n)
    fractions = rng.uniform(0, 1, n)
    lines = crossing_lines(obstacles, path, rng)
    usable = []
    for v, shift in zip(speeds, shifts):
        t_meet = lines[:, 0] / C.PED_MEET_SPEED + C.PED_MEET_DELAY + shift
        usable.append(lines[(lines[:, 5] >= v * np.minimum(C.PED_LEAD, t_meet)) & (lines[:, 6] >= C.PED_AFTER)])
    if min(map(len, usable)) == 0:
        return None
    for _ in range(tries):
        # kies eerst een plek langs het pad en dan een hoek: anders winnen plekken met veel hoeken
        chosen = []
        for table in usable:
            places = np.unique(table[:, 0])
            here = table[table[:, 0] == places[rng.integers(len(places))]]
            chosen.append(here[rng.integers(len(here))])
        if np.diff(np.sort([c[0] for c in chosen])).min() < C.PED_SPACING:
            continue
        peds = []
        for (s, x, y, dx, dy, before, after), v, shift, f in zip(chosen, speeds, shifts, fractions):
            t_meet = s / C.PED_MEET_SPEED + C.PED_MEET_DELAY + shift
            before = min(before, v * t_meet)                 # verschijnt nooit voor t = 0
            # verdubbelen: uniform tussen verschijnen en kruispunt
            peds.append(Pedestrian(float(s), (float(x), float(y)), (float(dx), float(dy)), float(v),
                                   float(before), float(after), float(t_meet), float(t_meet - f * before / v)))
        return sorted(peds, key=lambda q: q.s_cross)
    return None


def with_behaviour(pedestrians, behaviour):
    """E3: dezelfde voetgangers met ander gedrag. Geeft (voetgangers, factor op de snelheid).

    x1, x2, x3: op t_switch verandert de snelheid met die factor (x2 is precies S3).
    reverse: de voetganger keert om, kort nadat hij het pad is overgestoken. Het moment ligt uniform in
    [t_meet, t_meet + E3_REVERSE_WINDOW], maar altijd voor het eind van zijn lijn. We gebruiken hetzelfde
    random getal als voor t_switch, zodat er geen extra trekking nodig is."""
    factor = C.E3_BEHAVIOURS[behaviour]
    if behaviour != "reverse":
        return pedestrians, factor
    out = []
    for q in pedestrians:
        f = (q.t_meet - q.t_switch) * q.speed / q.before            # de oorspronkelijke U(0, 1)
        out.append(replace(q, t_switch=q.t_meet + f * min(C.E3_REVERSE_WINDOW, 0.9 * q.after / q.speed)))
    return out, factor


class Crowd:
    """Alle voetgangers van een run, vooraf uitgerekend op elke regelstap."""

    def __init__(self, pedestrians, doubling, steps, factor=C.PED_FACTOR):
        t = np.arange(steps + 1) * C.DT
        states = [q.state(t, doubling, factor) for q in pedestrians]
        self.pos = np.array([a for a, _ in states]).reshape(len(states), steps + 1, 2)
        self.vel = np.array([b for _, b in states]).reshape(len(states), steps + 1, 2)


class ConstantVelocity:
    """p_hat(t) = p(t0) + t * DT * v(t0), t = 1..N  (vgl. 10). Ziet alleen stap k."""
    name = "cv"

    def predict(self, crowd, k, N):
        t = np.arange(1, N + 1)[None, :, None] * C.DT
        return crowd.pos[:, k, None] + t * crowd.vel[:, k, None]


class Oracle:
    """De echte posities op stap k+1 .. k+N, inclusief verdubbelen, verschijnen en verdwijnen."""
    name = "oracle"

    def predict(self, crowd, k, N):
        return crowd.pos[:, k + 1:k + 1 + N]
