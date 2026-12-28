"""Deterministic local planning by sampling constant feasible commands."""
import numpy as np

import config as C
from dynamics import rollout
from planning import LocalPlanner


class GridPlanner(LocalPlanner):
    def __init__(self, horizon=C.GRID_HORIZON, margin=C.SAFETY_MARGIN, path=None):
        super().__init__(horizon, margin, path)
        acceleration = np.linspace(C.A_MIN, C.A_MAX, C.GRID_ACCELERATIONS)
        steering = np.linspace(-C.DELTA_MAX, C.DELTA_MAX, C.GRID_STEERING)
        commands = np.array([(a, delta) for a in acceleration for delta in steering])
        self.candidates = len(commands)
        self.controls = np.repeat(commands[:, None, :], horizon, axis=1)

    def plan(self, state, ped_prediction=None):
        states = rollout(state, self.controls)
        costs = self.costs(state, self.controls, states, ped_prediction)
        best = np.argmin(costs)
        self.trajectory = states[best]
        action = self.controls[best, 0]
        self.previous_steer = action[1]
        return action.copy()
