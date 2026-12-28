"""
reference_path.py -- HET REFERENTIEPAD
======================================
Maakt van de waypoints in config.py een glad pad en projecteert posities erop:
  s     [m] : afgelegde booglengte langs het pad (vooruitgang)
  e_lat [m] : dwarsafstand tot het pad (positief = links van het pad)
"""
import numpy as np
import config as C


def smooth_polyline(points, iterations):
    """Chaikin: vervang elke hoek herhaaldelijk door twee punten op 1/4 en 3/4."""
    for _ in range(iterations):
        q = 0.75 * points[:-1] + 0.25 * points[1:]
        r = 0.25 * points[:-1] + 0.75 * points[1:]
        points = np.vstack([points[:1], np.stack([q, r], axis=1).reshape(-1, 2), points[-1:]])
    return points


class ReferencePath:
    def __init__(self, waypoints=C.REF_WAYPOINTS, smoothing=C.PATH_SMOOTHING, ds=C.PATH_DS):
        pts = smooth_polyline(np.asarray(waypoints, float), smoothing)
        arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        n = int(np.ceil(arc[-1] / ds)) + 1
        self.s = np.linspace(0, arc[-1], n)
        self.xy = np.column_stack([np.interp(self.s, arc, pts[:, 0]), np.interp(self.s, arc, pts[:, 1])])
        tangent = np.gradient(self.xy, axis=0)
        self.tangent = tangent / np.linalg.norm(tangent, axis=1, keepdims=True)
        self.length = arc[-1]

    def project(self, xy, s_near, behind=0.5, ahead=3.0):
        """Projecteer punten (..., 2) op het pad en geef (s, e_lat).

        We zoeken alleen tussen s_near - behind en s_near + ahead. Het pad slingert langs
        zichzelf; zonder dit venster kan een punt naar een andere rijstrook springen.
        """
        lo = np.searchsorted(self.s, s_near - behind)
        hi = max(np.searchsorted(self.s, s_near + ahead), lo + 1)
        ref = self.xy[lo:hi].astype(np.float32)
        q = np.asarray(xy, np.float32)
        # |q - ref|^2 zonder |q|^2, want die term verandert het minimum niet
        i = np.argmin((ref ** 2).sum(1) - 2 * (q @ ref.T), axis=-1) + lo
        t, d = self.tangent[i], xy - self.xy[i]
        s = self.s[i] + (d * t).sum(-1)
        e_lat = t[..., 0] * d[..., 1] - t[..., 1] * d[..., 0]
        return s, e_lat
