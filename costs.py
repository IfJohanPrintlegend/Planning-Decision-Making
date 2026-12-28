"""
costs.py -- DE KOSTENFUNCTIE  (vgl. 7-9 van het rapport)
=======================================================
MPPI en DWA gebruiken precies dezelfde kosten. Een verschil in resultaat komt dus door de
manier van zoeken, niet door een ander doel. Kosten van rollout k:

  S_k = som_t [ - W_PROGRESS * (s_{t+1} - s_t)                      vooruitgang
                + W_LATERAL  * e_lat^2                              dwarsafwijking
                + W_PED      * max(0, r_c + r_p + d_safe - d)^2     veiligheidsmarge
                + C_COLL     * (I_statisch + I[d < r_c + r_p]) ]    botsingen

d = afstand van het voorspelde middelpunt van de voetganger tot de dichtstbijzijnde van de
N_CIRCLES cirkelmiddelpunten van de auto, r_c = cirkelstraal, r_p = PED_RADIUS.
"""
import numpy as np
import config as C


def covering_circles(n=C.N_CIRCLES):
    """Middelpunten (langs de auto-as) en straal van n cirkels die de rechthoek volledig bedekken."""
    piece = (C.CAR_FRONT - C.CAR_REAR) / n
    centres = C.CAR_REAR + piece * (np.arange(n) + 0.5)
    return centres, float(np.hypot(piece / 2, C.CAR_HALF_WIDTH))


def static_distance(xy):
    """Afstand [m] van punten (..., 2) tot de dichtstbijzijnde muur of pilaar (0 = erin)."""
    h, G = C.WALL_T / 2, C.GARAGE_SIZE
    x, y = xy[..., 0], xy[..., 1]
    dist = np.minimum(np.minimum(x, G - x), np.minimum(y, G - y))           # buitenmuren
    for x0, y0, x1, y1 in C.WALLS:
        dx = np.maximum(np.maximum(min(x0, x1) - h - x, x - max(x0, x1) - h), 0)
        dy = np.maximum(np.maximum(min(y0, y1) - h - y, y - max(y0, y1) - h), 0)
        dist = np.minimum(dist, np.hypot(dx, dy))
    for px, py in C.PILLARS:
        dist = np.minimum(dist, np.hypot(x - px, y - py) - C.PILLAR_RADIUS)
    return np.maximum(dist, 0.0)


class TrajectoryCost:
    GRID = 0.01     # [m] resolutie van de vooraf berekende afstandskaart

    def __init__(self, d_safe=C.D_SAFE):
        self.d_safe = d_safe
        self.offsets, self.r_c = covering_circles()
        ticks = np.arange(0, C.GARAGE_SIZE + self.GRID, self.GRID)
        gx, gy = np.meshgrid(ticks, ticks, indexing="ij")
        blocked = static_distance(np.stack([gx, gy], -1)) < self.r_c + C.STATIC_MARGIN
        self.blocked = np.pad(blocked, 1, constant_values=True)             # buiten de garage = botsing

    def __call__(self, states, path, s_now, ped_prediction=None):
        """states: (K, N+1, 4) met states[:, 0] = nu. ped_prediction: (N, 2) of None. Geeft S: (K,)."""
        future = states[:, 1:]
        ahead = C.V_MAX * C.DT * future.shape[1] + 0.5
        s, e_lat = path.project(future[..., :2], s_now, ahead=ahead)
        cost = -C.W_PROGRESS * (s[:, -1] - s_now)                           # telescopische som
        cost = cost + C.W_LATERAL * (e_lat ** 2).sum(1)

        cos, sin = np.cos(future[..., 2]), np.sin(future[..., 2])
        hit = np.zeros(future.shape[:2], bool)
        d2 = np.full(future.shape[:2], np.inf)
        for off in self.offsets:
            cx, cy = future[..., 0] + off * cos, future[..., 1] + off * sin
            ix = np.clip(np.rint(cx / self.GRID).astype(int) + 1, 0, self.blocked.shape[0] - 1)
            iy = np.clip(np.rint(cy / self.GRID).astype(int) + 1, 0, self.blocked.shape[1] - 1)
            hit |= self.blocked[ix, iy]
            if ped_prediction is not None:
                d2 = np.minimum(d2, (cx - ped_prediction[:, 0]) ** 2 + (cy - ped_prediction[:, 1]) ** 2)
        cost = cost + C.C_COLL * hit.sum(1)
        if ped_prediction is not None:
            gap = np.sqrt(d2) - self.r_c - C.PED_RADIUS                     # vrije afstand [m]
            cost = cost + C.W_PED * (np.maximum(0.0, self.d_safe - gap) ** 2).sum(1)
            cost = cost + C.C_COLL * (gap < 0).sum(1)
        return cost
