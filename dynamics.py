"""
dynamics.py -- HET AUTOMODEL
============================
Kinematisch bicycle model: toestand x = (x, y, theta, v), input u = (a, delta).

Werkt ook voor K rollouts tegelijk (arrays met vorm (K, 4) en (K, 2)),
dat gebruiken MPPI en DWA.
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np


def step(state, u, dt=C.DT):
    x, y, th, v = state[..., 0], state[..., 1], state[..., 2], state[..., 3]
    a = np.clip(u[..., 0], C.A_MIN, C.A_MAX)
    delta = np.clip(u[..., 1], -C.DELTA_MAX, C.DELTA_MAX)
    x_new = x + v * np.cos(th) * dt
    y_new = y + v * np.sin(th) * dt
    th_new = (th + v / C.L * np.tan(delta) * dt + np.pi) % (2 * np.pi) - np.pi
    v_new = np.clip(v + a * dt, 0.0, C.V_MAX)
    return np.stack([x_new, y_new, th_new, v_new], axis=-1)


def rollout(state, U, dt=C.DT):
    """Voorspel K trajecten: state (4,), U (K, N, 2) -> toestanden (K, N+1, 4), inclusief de start."""
    K, N, _ = U.shape
    X = np.empty((K, N + 1, 4))
    X[:, 0] = state
    for t in range(N):
        X[:, t + 1] = step(X[:, t], U[:, t], dt)
    return X
