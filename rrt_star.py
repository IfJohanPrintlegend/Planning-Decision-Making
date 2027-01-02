"""
rrt_star.py -- DE GLOBALE PLANNER
=================================
RRT* (Karaman & Frazzoli 2011) voor een punt in het vlak, zelf geschreven in NumPy.
De auto wordt meegenomen door alle obstakels op te blazen met RRT_INFLATION.

Per iteratie:
 1. kies een willekeurig punt (soms het doel) en zet vanaf de dichtstbijzijnde knoop een stap ernaartoe
 2. verbind het nieuwe punt met de buur die de kortste route vanaf de start geeft
 3. herbedraad: loopt een buur korter via het nieuwe punt, dan krijgt hij dat als ouder
Stap 2 en 3 maken het verschil met gewone RRT: het pad wordt korter naarmate er meer samples zijn.

ObstacleMap rekent afstanden tot muren en pilaren vooraf uit op een raster.
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np


def static_distance(xy, pillars):
    """Afstand [m] van punten (..., 2) tot de dichtstbijzijnde muur of pilaar (0 = erin)."""
    h, G = C.WALL_T / 2, C.GARAGE_SIZE
    x, y = xy[..., 0], xy[..., 1]
    dist = np.minimum(np.minimum(x, G - x), np.minimum(y, G - y))           # buitenmuren
    for x0, y0, x1, y1 in C.WALLS:
        dx = np.maximum(np.maximum(min(x0, x1) - h - x, x - max(x0, x1) - h), 0)
        dy = np.maximum(np.maximum(min(y0, y1) - h - y, y - max(y0, y1) - h), 0)
        dist = np.minimum(dist, np.hypot(dx, dy))
    for px, py in pillars:
        dist = np.minimum(dist, np.hypot(x - px, y - py) - C.PILLAR_RADIUS)
    return np.maximum(dist, 0.0)


class ObstacleMap:
    GRID = 0.01     # [m] rasterafstand; de afrondfout is hooguit GRID / sqrt(2) = 0.7 cm

    def __init__(self, pillars):
        self.pillars = np.asarray(pillars, float).reshape(-1, 2)
        ticks = np.arange(round(C.GARAGE_SIZE / self.GRID) + 1) * self.GRID
        gx, gy = np.meshgrid(ticks, ticks, indexing="ij")
        self.dist = static_distance(np.stack([gx, gy], -1), self.pillars)

    def distance(self, xy):
        """Afstand [m] uit het raster (dichtstbijzijnde rasterpunt); buiten de garage 0."""
        i = np.rint(np.asarray(xy) / self.GRID).astype(int)
        n = len(self.dist)
        inside = ((i >= 0) & (i < n)).all(-1)
        i = np.clip(i, 0, n - 1)
        return np.where(inside, self.dist[i[..., 0], i[..., 1]], 0.0)

    def smooth_distance(self, xy):
        """Als distance(), maar bilineair geïnterpoleerd: nodig om afgeleiden te bepalen."""
        q = np.clip(np.asarray(xy) / self.GRID, 0, len(self.dist) - 1.001)
        i = q.astype(int)
        fx, fy = (q - i)[..., 0], (q - i)[..., 1]
        i, j, D = i[..., 0], i[..., 1], self.dist
        return (D[i, j] * (1 - fx) * (1 - fy) + D[i + 1, j] * fx * (1 - fy)
                + D[i, j + 1] * (1 - fx) * fy + D[i + 1, j + 1] * fx * fy)

    def free_segments(self, a, b, radius):
        """True als het lijnstuk a -> b (..., 2) overal verder dan radius van obstakels blijft."""
        a, b = np.broadcast_arrays(np.asarray(a, float), np.asarray(b, float))
        n = max(2, int(np.linalg.norm(b - a, axis=-1).max() / 0.02) + 2)
        t = np.linspace(0, 1, n)[:, None]
        return (self.distance(a[..., None, :] + (b - a)[..., None, :] * t) > radius).all(-1)


def rrt_star(obstacles, start, goal, rng, iterations=C.RRT_ITERATIONS, radius=C.RRT_INFLATION):
    """Geeft de waypoints (M, 2) van start naar doel, of None als er geen pad is gevonden."""
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    nodes, parent, cost = np.zeros((iterations + 1, 2)), np.zeros(iterations + 1, int), np.zeros(iterations + 1)
    nodes[0], parent[0], n = start, -1, 1
    for _ in range(iterations):
        q = goal if rng.random() < C.RRT_GOAL_BIAS else rng.uniform(0, C.GARAGE_SIZE, 2)     # 1
        d = np.linalg.norm(nodes[:n] - q, axis=1)
        i = int(d.argmin())
        if d[i] > C.RRT_STEP:
            q = nodes[i] + (q - nodes[i]) * C.RRT_STEP / d[i]
        d = np.linalg.norm(nodes[:n] - q, axis=1)
        if obstacles.distance(q) <= radius or d.min() < 1e-9:
            continue
        near = np.flatnonzero(d <= C.RRT_RADIUS)
        near = near[obstacles.free_segments(nodes[near], q, radius)]
        if len(near) == 0:
            continue
        via = cost[near] + d[near]                                                            # 2
        nodes[n], parent[n], cost[n] = q, near[via.argmin()], via.min()
        for j in near:                                                                        # 3
            gain = cost[j] - (cost[n] + d[j])
            if gain > 1e-9:
                parent[j], todo = n, [j]
                while todo:                      # alle nakomelingen worden evenveel korter
                    k = todo.pop()
                    cost[k] -= gain
                    todo.extend(np.flatnonzero(parent[:n] == k))
        n += 1
    d = np.linalg.norm(nodes[:n] - goal, axis=1)
    ends = np.flatnonzero(d <= C.RRT_STEP)
    ends = ends[obstacles.free_segments(nodes[ends], goal, radius)] if len(ends) else ends
    if len(ends) == 0:
        return None
    k = int(ends[(cost[ends] + d[ends]).argmin()])
    points = [goal] if d[k] > 1e-9 else []
    while k >= 0:
        points.append(nodes[k])
        k = parent[k]
    return np.array(points[::-1])
