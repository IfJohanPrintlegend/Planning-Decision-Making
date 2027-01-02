"""
dwa.py -- BASELINE: DYNAMIC WINDOW APPROACH VOOR EEN AUTO
=========================================================
Tweede lokale planner (feedbackpunt 5). Zelfde model, kosten, pad en voorspelling als MPPI.
Het verschil is het zoeken: DWA is deterministisch, houdt één (snelheid, stuurhoek) vast over
de hele horizon en kiest simpelweg de goedkoopste kandidaat. Geen ruis, middeling of geheugen.

Per regelstap:
 1. dynamisch venster: snelheden die binnen de horizon haalbaar zijn met A_MIN..A_MAX
 2. raster van doelsnelheden x stuurhoeken; rem of versnel naar de doelsnelheid en houd die vast
 3. kosten per kandidaat (costs.py), voer de eerste input van de beste uit
Aanpassing t.o.v. de originele DWA (Fox e.a. 1997, voor robots met v en omega): we samplen
stuurhoeken in plaats van draaisnelheden, zodat elke kandidaat voor een auto uitvoerbaar is.
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
from costs import TrajectoryCost
from dynamics import rollout


class DWA:
    name = "dwa"

    def __init__(self, obstacles, seed=0, N=C.DWA_N, n_speed=C.DWA_N_SPEED, n_steer=C.DWA_N_STEER, d_safe=C.D_SAFE):
        # seed wordt niet gebruikt (deterministisch), maar houdt de aanroep gelijk aan MPPI
        self.N, self.n_speed, self.n_steer = N, n_speed, n_steer
        self.K = n_speed * n_steer
        self.cost = TrajectoryCost(obstacles, d_safe)
        self.s = 0.0
        self.last = {}

    def candidates(self, v):
        """Alle kandidaat-inputreeksen (K, N, 2) vanuit snelheid v."""
        T = self.N * C.DT
        speeds = np.linspace(max(0.0, v + C.A_MIN * T), min(C.V_MAX, v + C.A_MAX * T), self.n_speed)
        steers = np.linspace(-C.DELTA_MAX, C.DELTA_MAX, self.n_steer)
        target, delta = (g.ravel() for g in np.meshgrid(speeds, steers, indexing="ij"))
        U = np.empty((self.K, self.N, 2))
        U[..., 1] = delta[:, None]
        speed = np.full(self.K, v)
        for t in range(self.N):
            U[:, t, 0] = np.clip((target - speed) / C.DT, C.A_MIN, C.A_MAX)
            speed = speed + U[:, t, 0] * C.DT
        return U

    def plan(self, observation, path):
        state, predictions = observation
        self.s = float(path.project(state[:2], self.s, ahead=0.5)[0])
        U = self.candidates(float(np.clip(state[3], 0.0, C.V_MAX)))
        X = rollout(state, U)
        S = self.cost(X, path, self.s, predictions)
        best = int(np.argmin(S))
        self.last = dict(samples=X, weights=None, plan=X[best])
        return U[best, 0].copy()
