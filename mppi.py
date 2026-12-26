"""
mppi.py -- DE PLANNER
=====================
MPPI-planner in NumPy. STAP 3: hier komt het echte algoritme.

Per regelstap:
 1. sample K ruisreeksen rond de nominale inputs U (N x 2)
 2. rol ze uit met dynamics.step
 3. bereken de kosten (pad volgen, voetganger, botsingen)
 4. gewichten w_k = exp(-(S_k - min S) / lambda), genormaliseerd
 5. U <- gewogen gemiddelde; voer U[0] uit, schuif U één stap op
"""
import numpy as np
import config as C


class MPPI:
    def __init__(self):
        self.U = np.zeros((C.N, 2))

    def plan(self, state, ped_prediction=None):
        """Geeft de input (a, delta) voor deze stap. Nu nog een placeholder."""
        return np.array([0.5, 0.0])     # TODO: vervangen door MPPI
