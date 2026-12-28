"""Seeded pedestrian truth, kept separate from constant-velocity forecasting."""
from dataclasses import dataclass

import numpy as np

import config as C


SCENARIOS = {"S0": "absent", "S1": "continue", "S2": "stop",
             "S3": "reverse", "S4": "accelerate"}
LENGTH = float(np.linalg.norm(C.PED_END - C.PED_START))


def predict_cv(position, velocity, horizon):
    """Only observations are available. Row zero is one control step ahead."""
    return position + C.DT * np.arange(1, horizon + 1)[:, None] * velocity


@dataclass(frozen=True)
class Scenario:
    name: str
    seed: int
    nominal_speed: float | None = None
    speed: float | None = None
    offset: float | None = None
    change_time: float | None = None


def generate_scenario(name, seed, speed=C.PED_SPEED):
    if name not in SCENARIOS or seed < 0:
        raise ValueError("Choose S0-S4 and a nonnegative seed")
    if name == "S0":
        return Scenario(name, seed)
    if not np.isfinite(speed) or speed <= 0:
        raise ValueError("Pedestrian speed must be positive")
    # Independent from MPPI's stream. Pair the same random draws across behaviours.
    rng = np.random.default_rng([seed, 1])
    offset = rng.uniform(0., 0.20)
    actual = speed * rng.uniform(0.90, 1.10)
    # Aim changes near one of the two intersections with the reference path.
    crossing = 2.07 if speed < 0.4 else 4.25  # distance along the trimmed diagonal [m]
    event = (crossing - offset) / actual + rng.uniform(-1.5, 0.5)
    switch = max(1, round(event / C.DT)) * C.DT
    return Scenario(name, seed, speed, actual, offset, None if name == "S1" else switch)


class Pedestrian:
    def __init__(self, speed=C.PED_SPEED, *, scenario=None):
        self.scenario = scenario or Scenario("S1", 0, speed, speed, 0.)
        if self.scenario.name == "S0":
            raise ValueError("S0 has no pedestrian")
        self.pos, self.vel = self.state_at(0.)

    def state_at(self, t):
        """Piecewise linear motion. Velocity at the change instant is right-continuous."""
        case = self.scenario
        distance = case.offset + case.speed * t
        speed = case.speed
        if case.change_time is not None and t >= case.change_time - 1e-10:
            speed *= {"S2": 0., "S3": -1., "S4": 2.}[case.name]
            distance += (speed - case.speed) * (t - case.change_time)
        if distance >= LENGTH or (distance <= 0 and speed < 0):
            speed = 0.
        position = C.PED_START + C.PED_DIRECTION * np.clip(distance, 0., LENGTH)
        return position, C.PED_DIRECTION * speed

    def update(self, t, dt=C.DT):
        self.pos, self.vel = self.state_at(t + dt)
