"""
reference_path.py -- VAN RRT*-PAD NAAR REFERENTIEPAD
====================================================
  shortcut(...)   : trekt willekeurige stukken van het RRT*-pad recht als dat botsingsvrij kan
  smooth(...)     : maakt de bochten zo ruim dat de auto ze kan rijden
  drivable(...)   : controleert bochtstraal en vrije ruimte
  ReferencePath   : herbemonstert op vaste afstand en projecteert posities op het pad:
                    s [m] = booglengte (voortgang), e_lat [m] = dwarsafstand (positief = links)
"""
import config as C              # eerst: zet het aantal rekenthreads
import numpy as np


def resample(points, ds):
    """Punten op (vrijwel) gelijke onderlinge afstand ds langs de lijn door points."""
    points = np.asarray(points, float)
    arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    s = np.linspace(0, arc[-1], int(np.ceil(arc[-1] / ds)) + 1)
    return np.column_stack([np.interp(s, arc, points[:, 0]), np.interp(s, arc, points[:, 1])])


def shortcut(points, obstacles, rng, radius=C.RRT_INFLATION, tries=C.SHORTCUT_TRIES):
    points = resample(points, 0.1)
    for _ in range(tries):
        i, j = sorted(rng.integers(0, len(points), 2))
        if j - i > 1 and obstacles.free_segments(points[i], points[j], radius):
            points = np.vstack([points[:i], resample(points[[i, j]], 0.1), points[j + 1:]])
    return points


def covering_circles(n=C.N_CIRCLES):
    """Middelpunten (langs de auto-as) en straal van n cirkels die de rechthoek volledig bedekken."""
    piece = (C.CAR_FRONT - C.CAR_REAR) / n
    centres = C.CAR_REAR + piece * (np.arange(n) + 0.5)
    return centres, float(np.hypot(piece / 2, C.CAR_HALF_WIDTH))


def curvature(P):
    """Kromming [1/m] in de binnenste punten van paden (..., M, 2)."""
    d1 = (P[..., 2:, :] - P[..., :-2, :]) / 2
    d2 = P[..., 2:, :] - 2 * P[..., 1:-1, :] + P[..., :-2, :]
    return (d1[..., 0] * d2[..., 1] - d1[..., 1] * d2[..., 0]) / np.maximum((d1 ** 2).sum(-1), 1e-9) ** 1.5


def path_clearance(P, distance):
    """Vrije ruimte [m] van elk van de cirkels van de auto als hij raakend aan het pad rijdt."""
    offsets, r = covering_circles()
    t = np.gradient(P, axis=-2)
    t = t / np.maximum(np.linalg.norm(t, axis=-1, keepdims=True), 1e-9)
    return distance(P[..., None, :, :] + offsets[:, None, None] * t[..., None, :, :]) - r


def smooth(points, obstacles, heading, ds=0.25, iterations=40):
    """Kleinste-kwadraten (Levenberg-Marquardt) over de tussenpunten. Bestraft te krappe bochten,
    te weinig ruimte en onnodige lengte/kronkels. Start, startrichting en doel blijven vast."""
    P = resample(points, ds)
    ds = np.linalg.norm(np.diff(P, axis=0), axis=1).mean()
    P[1] = P[0] + ds * np.array([np.cos(heading), np.sin(heading)])
    M = len(P)

    def residuals(Q):
        k = curvature(Q)
        clear = path_clearance(Q, obstacles.smooth_distance)
        step = np.diff(Q, axis=-2)
        flat = lambda a: a.reshape(*Q.shape[:-2], -1)                                # noqa: E731
        return np.concatenate([C.SMOOTH_CURVATURE * np.maximum(0, np.abs(k) - 1 / C.PATH_RMIN), 0.05 * k, C.SMOOTH_CHANGE * np.diff(k, axis=-1),
                               flat(20.0 * np.maximum(0, C.PATH_MARGIN - clear)),
                               2.0 * (np.linalg.norm(step, axis=-1) - ds) / ds,
                               flat(0.15 * step / ds)], axis=-1)

    n, eps, mu = 2 * (M - 3), 1e-3, 1.0
    bumps = np.zeros((n, M, 2))
    bumps[np.arange(n), 2 + np.arange(n) // 2, np.arange(n) % 2] = eps
    r = residuals(P)
    for _ in range(iterations):
        J = ((residuals(P + bumps) - residuals(P - bumps)) / (2 * eps)).T
        step = np.linalg.solve(J.T @ J + mu * np.eye(n), -J.T @ r)
        new = P.copy()
        new[2:-1] += np.clip(step, -0.15, 0.15).reshape(-1, 2)
        r_new = residuals(new)
        if r_new @ r_new < r @ r:
            gain = r @ r - r_new @ r_new
            P, r, mu = new, r_new, max(mu / 3, 1e-3)
            if gain < 1e-4:
                break
        else:
            mu *= 4
            if mu > 1e6:
                break
    return spline(P, C.PATH_DS)


def spline(P, ds):
    """Natuurlijke kubische spline door de punten P, bemonsterd op afstand ds."""
    t = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    h, n = np.diff(t), len(P)
    A, b = np.eye(n), np.zeros((n, 2))
    for i in range(1, n - 1):                 # stelsel voor de tweede afgeleiden m
        A[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
        b[i] = 6 * ((P[i + 1] - P[i]) / h[i] - (P[i] - P[i - 1]) / h[i - 1])
    m = np.linalg.solve(A, b)
    q = np.linspace(0, t[-1], int(t[-1] / 0.01) + 1)
    i = np.clip(np.searchsorted(t, q) - 1, 0, n - 2)
    a, c, hi = (t[i + 1] - q)[:, None], (q - t[i])[:, None], h[i][:, None]
    xy = (m[i] * a ** 3 + m[i + 1] * c ** 3) / (6 * hi) + (P[i] / hi - m[i] * hi / 6) * a \
        + (P[i + 1] / hi - m[i + 1] * hi / 6) * c
    return resample(xy, ds)


def path_quality(points, obstacles):
    """(kleinste bochtstraal [m], kleinste vrije ruimte van de auto op het pad [m])."""
    k = np.abs(curvature(points[::2]))                # over 2 x 0.10 m, anders telt afrondruis mee
    return float(1 / max(k.max(), 1e-9)), float(path_clearance(points, obstacles.distance).min())


def drivable(points, obstacles):
    radius, clear = path_quality(points, obstacles)
    return radius >= C.PATH_RMIN_OK and clear >= C.PATH_MARGIN_OK


class ReferencePath:
    def __init__(self, points, ds=C.PATH_DS):
        self.xy = resample(points, ds)
        self.s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(self.xy, axis=0), axis=1))]
        self.length = float(self.s[-1])
        tangent = np.gradient(self.xy, axis=0)
        self.tangent = tangent / np.linalg.norm(tangent, axis=1, keepdims=True)

    def project(self, xy, s_near, behind=0.5, ahead=3.0):
        """Projecteer punten (..., 2) op het pad en geef (s, e_lat).

        We zoeken alleen tussen s_near - behind en s_near + ahead. Het pad slingert langs
        zichzelf; zonder dit venster kan een punt naar een andere rijstrook springen.
        """
        lo = min(np.searchsorted(self.s, s_near - behind), len(self.s) - 1)
        hi = max(np.searchsorted(self.s, s_near + ahead), lo + 1)
        ref = self.xy[lo:hi].astype(np.float32)
        q = np.asarray(xy, np.float32)
        # |q - ref|^2 zonder |q|^2, want die term verandert het minimum niet
        i = np.argmin((ref ** 2).sum(1) - 2 * (q @ ref.T), axis=-1) + lo
        t, d = self.tangent[i], xy - self.xy[i]
        s = np.clip(self.s[i] + (d * t).sum(-1), 0.0, self.length)
        e_lat = t[..., 0] * d[..., 1] - t[..., 1] * d[..., 0]
        return s, e_lat
