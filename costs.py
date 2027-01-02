"""
costs.py -- DE KOSTENFUNCTIE  (vgl. 7-9 van het rapport)
=======================================================
MPPI en DWA gebruiken precies dezelfde kosten. Een verschil in resultaat komt dus door de
manier van zoeken, niet door een ander doel. Kosten van rollout k:

  S_k = som_t [ - W_PROGRESS * (s_{t+1} - s_t)                            vooruitgang
                + W_LATERAL  * e_lat^2                                    dwarsafwijking
                + W_PED      * som_i max(0, r_c + r_p + d_safe - d_i)^2   veiligheidsmarge
                + C_COLL     * (I_statisch + som_i I[d_i < r_c + r_p]) ]  botsingen

i loopt over de voetgangers, d_i = afstand van het voorspelde middelpunt van voetganger i tot de
dichtstbijzijnde van de N_CIRCLES cirkelmiddelpunten van de auto, r_c = cirkelstraal, r_p = PED_RADIUS.
Een voetganger die er (volgens de voorspelling) niet is, telt niet mee.
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np
from reference_path import covering_circles


class TrajectoryCost:
    def __init__(self, obstacles, d_safe=C.D_SAFE):
        self.d_safe = d_safe
        self.offsets, self.r_c = covering_circles()
        self.grid = obstacles.GRID
        blocked = obstacles.dist < self.r_c + C.STATIC_MARGIN
        self.blocked = np.pad(blocked, 1, constant_values=True)             # buiten de garage = botsing

    def __call__(self, states, path, s_now, predictions=None):
        """states: (K, N+1, 4) met states[:, 0] = nu. predictions: (P, N, 2), NaN = niet aanwezig.
        Geeft S: (K,)."""
        future = states[:, 1:]
        ahead = C.V_MAX * C.DT * future.shape[1] + 0.5
        s, e_lat = path.project(future[..., :2], s_now, ahead=ahead)
        cost = -C.W_PROGRESS * (s[:, -1] - s_now)                           # telescopische som
        cost = cost + C.W_LATERAL * (e_lat ** 2).sum(1)

        cos, sin = np.cos(future[..., 2]), np.sin(future[..., 2])
        circles = [(future[..., 0] + o * cos, future[..., 1] + o * sin) for o in self.offsets]
        hit = np.zeros(future.shape[:2], bool)
        for cx, cy in circles:
            ix = np.clip(np.rint(cx / self.grid).astype(int) + 1, 0, self.blocked.shape[0] - 1)
            iy = np.clip(np.rint(cy / self.grid).astype(int) + 1, 0, self.blocked.shape[1] - 1)
            hit |= self.blocked[ix, iy]
        cost = cost + C.C_COLL * hit.sum(1)

        for q in (() if predictions is None else predictions):
            here = np.isfinite(q[:, 0])
            if not here.any():
                continue
            d2 = np.min([(cx[:, here] - q[here, 0]) ** 2 + (cy[:, here] - q[here, 1]) ** 2 for cx, cy in circles], 0)
            gap = np.sqrt(d2) - self.r_c - C.PED_RADIUS                     # vrije afstand [m]
            cost = cost + C.W_PED * (np.maximum(0.0, self.d_safe - gap) ** 2).sum(1)
            cost = cost + C.C_COLL * (gap < 0).sum(1)
        return cost
