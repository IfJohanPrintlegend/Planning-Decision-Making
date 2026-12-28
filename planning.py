"""Path projection, occupied geometry and shared local planner objective."""
from functools import lru_cache

import numpy as np

import config as C


class ReferencePath:
    def __init__(self, points=C.REF_WAYPOINTS):
        self.points = np.asarray(points, dtype=float)
        vectors = np.diff(self.points, axis=0)
        self.length = np.linalg.norm(vectors, axis=1)
        if not len(vectors) or np.any(self.length == 0):
            raise ValueError("Provide at least two distinct consecutive waypoints")
        self.unit = vectors / self.length[:, None]
        self.s = np.r_[0., self.length.cumsum()]

    def project(self, x, y, interval=None):
        """Arc length and squared cross-track distance on the nearest segment."""
        best = np.full(np.shape(x), np.inf)
        progress = np.zeros_like(best)
        for i, ((px, py), (ux, uy)) in enumerate(zip(self.points, self.unit)):
            if interval and (self.s[i+1] < interval[0] or self.s[i] > interval[1]):
                continue
            dx, dy = x - px, y - py
            along = np.clip(dx * ux + dy * uy, 0., self.length[i])
            error = (dx - along * ux)**2 + (dy - along * uy)**2
            progress = np.where(error < best, self.s[i] + along, progress)
            best = np.minimum(best, error)
        return progress, best


def obstacle_distance(x, y):
    """Point to nearest solid. Zero or negative inside, metres outside."""
    gap = np.minimum(np.minimum(x, y), C.GARAGE_SIZE - np.maximum(x, y))
    for left, right, bottom, top in C.WALL_BOXES:
        dx = np.maximum(0., np.maximum(left - x, x - right))
        dy = np.maximum(0., np.maximum(bottom - y, y - top))
        gap = np.minimum(gap, np.sqrt(dx**2 + dy**2))
    for px, py in C.PILLARS:
        gap = np.minimum(gap, np.sqrt((x-px)**2 + (y-py)**2) - C.PILLAR_RADIUS)
    return gap


GRID = 0.01


@lru_cache(maxsize=1)
def distance_map():
    """Cache static geometry once per process. Subtract worst rounding error."""
    axis = np.arange(round(C.GARAGE_SIZE / GRID) + 1) * GRID
    return obstacle_distance(axis[:, None], axis[None, :]) - GRID / np.sqrt(2)


def clearances(states, prediction):
    """Minimum surface gaps for the three-disc cover of the vehicle."""
    x, y, yaw = states[..., 0], states[..., 1], states[..., 2]
    dx, dy = np.cos(yaw), np.sin(yaw)
    grid = distance_map()
    static, ped_sq = np.inf, np.inf
    for offset in C.CAR_OFFSETS:
        cx, cy = x + offset * dx, y + offset * dy
        i = np.clip(np.rint(cx / GRID).astype(int), 0, len(grid)-1)
        j = np.clip(np.rint(cy / GRID).astype(int), 0, len(grid)-1)
        static = np.minimum(static, grid[i, j])
        if prediction is not None:
            ped_sq = np.minimum(ped_sq, (cx - prediction[:, 0])**2 + (cy - prediction[:, 1])**2)
    return static - C.CAR_RADIUS, np.sqrt(ped_sq) - C.CAR_RADIUS - C.PED_RADIUS


class LocalPlanner:
    """Inputs to plan are a measured car state and an optional (N, 2) forecast."""
    def __init__(self, horizon, margin, path=None):
        if horizon < 1 or not np.isfinite(margin) or margin < 0:
            raise ValueError("Require horizon >= 1 and finite nonnegative safety margin")
        self.horizon = horizon
        self.margin = margin
        self.path = path if path is not None else ReferencePath()
        self.previous_steer = 0.
        self.trajectory = None
        self.samples = None
        distance_map()  # preparation excluded from per-decision time

    def costs(self, state, controls, states, prediction):
        """Score bounded controls and their successor states, through first goal entry."""
        x, y = states[..., 0], states[..., 1]
        s0, _ = self.path.project(*state[:2])
        # Only consider nearby segments to avoid jumping to another lane.
        reach = self.horizon * C.DT * C.V_MAX
        s, error_sq = self.path.project(x, y, (s0 - 0.5, s0 + reach + 0.5))
        static, ped = clearances(states, prediction)
        steer = controls[..., 1]
        change = np.diff(steer, axis=1, prepend=self.previous_steer)
        cost = (C.W_LATERAL * error_sq
                + C.W_STATIC * np.maximum(0., C.STATIC_MARGIN - static)**2
                + C.W_PEDESTRIAN * np.maximum(0., self.margin - ped)**2
                + C.COLLISION_COST * (static <= 0.)
                + C.COLLISION_COST * (ped <= 0.)
                + C.W_ACCEL * controls[..., 0]**2
                + C.W_STEER * steer**2 + C.W_CHANGE * change**2)
        reached = (x - C.GOAL[0])**2 + (y - C.GOAL[1])**2 <= C.GOAL_TOL**2
        # The sum of incremental progress rewards telescopes.
        if reached.any():
            cost[:, 1:] *= ~np.logical_or.accumulate(reached[:, :-1], axis=1)
            end_s = np.where(reached.any(axis=1), self.path.s[-1], s[:, -1])
        else:
            end_s = s[:, -1]
        return cost.sum(axis=1) - C.W_PROGRESS * (end_s - s0)
