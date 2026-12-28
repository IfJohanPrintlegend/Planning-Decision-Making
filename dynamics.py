"""
dynamics.py -- HET AUTOMODEL
============================
Kinematisch bicycle model: toestand x = (x, y, theta, v), input u = (a, delta).

Werkt ook voor K rollouts tegelijk (arrays met vorm (K, 4) en (K, 2)),
gebruikt door beide planners.
"""
import numpy as np
import config as C


def limit_controls(u):
    return np.clip(u, [C.A_MIN, -C.DELTA_MAX], [C.A_MAX, C.DELTA_MAX])


def step(state, u, dt=C.DT):
    """Forward Euler with the rear axle as origin, broadcast over leading axes."""
    state = np.asarray(state)
    u = limit_controls(u)
    x, y, th, v = state[..., 0], state[..., 1], state[..., 2], state[..., 3]
    a, delta = u[..., 0], u[..., 1]
    x_new = x + v * np.cos(th) * dt
    y_new = y + v * np.sin(th) * dt
    th_new = (th + v / C.L * np.tan(delta) * dt + np.pi) % (2 * np.pi) - np.pi
    v_new = np.clip(v + a * dt, 0.0, C.V_MAX)
    return np.stack(np.broadcast_arrays(x_new, y_new, th_new, v_new), axis=-1)


def rollout(state, controls):
    """Apply K sequences in parallel. Return (K, N, 4), excluding the initial pose."""
    states = np.empty((*controls.shape[:2], 4))
    for t in range(controls.shape[1]):
        state = step(state, controls[:, t])
        states[:, t] = state
    return states
