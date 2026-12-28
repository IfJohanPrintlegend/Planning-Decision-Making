"""Gaussian importance-sampled MPPI with a bounded bicycle actuator."""
import numpy as np

import config as C
from dynamics import limit_controls, rollout
from planning import LocalPlanner


def importance_weights(scores, temperature):
    """Stable soft minimum over costs including the proposal correction."""
    weights = np.exp(-(scores - np.min(scores)) / temperature)
    return weights / weights.sum()


class MPPI(LocalPlanner):
    def __init__(self, seed=0, samples=C.K, horizon=C.N, margin=C.SAFETY_MARGIN,
                 temperature=C.LAMBDA, sigma=C.SIGMA, path=None):
        super().__init__(horizon, margin, path)
        self.sigma = np.asarray(sigma, dtype=float)
        if samples < 1 or not np.isfinite(temperature) or temperature <= 0:
            raise ValueError("Require positive K and temperature")
        if self.sigma.shape != (2,) or not np.all(np.isfinite(self.sigma) & (self.sigma > 0)):
            raise ValueError("Require positive acceleration and steering standard deviations")
        self.candidates = samples
        self.temperature = temperature
        self.rng = np.random.default_rng(seed)
        self.U = np.zeros((horizon, 2))

    def plan(self, state, ped_prediction=None):
        noise = self.rng.normal(size=(self.candidates, self.horizon, 2)) * self.sigma
        controls = limit_controls(self.U + noise)
        states = rollout(state, controls)
        costs = self.costs(state, controls, states, ped_prediction)
        # Gaussian log(q/p) on *raw* samples. The U-only term cancels.
        correction = np.einsum("ktd,td->k", noise, self.U / self.sigma**2)
        self.weights = importance_weights(costs + self.temperature * correction, self.temperature)
        updated = limit_controls(self.U + np.einsum("k,ktd->td", self.weights, noise))
        self.trajectory = rollout(state, updated[None])[0]
        self.samples = states[:30]
        self.previous_steer = updated[0, 1]
        self.U[:-1] = updated[1:]
        self.U[-1] = 0.
        return updated[0].copy()
