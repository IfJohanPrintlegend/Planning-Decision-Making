"""
statistics_tools.py -- STATISTIEK
=================================
Zelf geschreven met NumPy, getest tegen bekende waarden (tests/test_statistiek.py):
  wilson(k, n)               95%-interval voor een percentage
  mcnemar_exact(b, c)        exacte tweezijdige McNemar-toets voor gepaarde successen
  bootstrap_median(d)        95%-bootstrap-interval voor de mediaan van gepaarde verschillen
"""
from math import comb
import numpy as np


def wilson(k, n, z=1.959964):
    """Wilson-interval voor k van de n; werkt ook bij 0% en 100%."""
    if n == 0:
        return np.nan, np.nan
    p, d = k / n, 1 + z * z / n
    mid, half = (p + z * z / (2 * n)) / d, z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, mid - half), min(1.0, mid + half)


def mcnemar_exact(b, c):
    """p-waarde. b = alleen de eerste slaagt, c = alleen de tweede slaagt. Onder H0 is b ~ Bin(b + c, 1/2).
    Paren met dezelfde uitkomst dragen niets bij."""
    n = b + c
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def bootstrap_median(differences, samples=10000, seed=0):
    """(mediaan, ondergrens, bovengrens) door de paren met teruglegging opnieuw te trekken."""
    d = np.asarray(differences, float)
    d = d[np.isfinite(d)]
    if len(d) == 0:
        return np.nan, np.nan, np.nan
    rng = np.random.default_rng(seed)
    medians = np.median(d[rng.integers(0, len(d), (samples, len(d)))], axis=1)
    return float(np.median(d)), *map(float, np.percentile(medians, [2.5, 97.5]))
