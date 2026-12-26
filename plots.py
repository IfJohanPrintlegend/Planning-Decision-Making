"""Plots voor het rapport (matplotlib). Nu: baan van de laatste run.
STAP 6: grafieken van de experimentresultaten toevoegen.

    python plots.py
"""
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import config as C

log = np.load("last_run.npy")          # kolommen: t, x, y, theta, v, ped_x, ped_y
fig, ax = plt.subplots(figsize=(5, 5))
ax.add_patch(Rectangle((0, 0), C.GARAGE_SIZE, C.GARAGE_SIZE, fill=False, lw=2))
for (x0, y0, x1, y1) in C.WALLS:
    ax.plot([x0, x1], [y0, y1], "k-", lw=3)
ax.plot(C.REF_WAYPOINTS[:, 0], C.REF_WAYPOINTS[:, 1], ":", color="gray", label="reference path")
ax.plot([C.PED_START[0], C.PED_END[0]], [C.PED_START[1], C.PED_END[1]], "r:", lw=1)
for (x, y) in C.PILLARS:
    ax.add_patch(Circle((x, y), C.PILLAR_RADIUS, color="indigo"))
ax.add_patch(Circle(C.GOAL, C.GOAL_TOL, color="g", alpha=0.3))
ax.plot(log[:, 1], log[:, 2], "b-", label="car")
ax.plot(log[:, 5], log[:, 6], "r-", label="pedestrian")
ax.set_aspect("equal"); ax.legend(); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
plt.savefig("trajectory.png", dpi=150)
print("-> trajectory.png")
plt.show()
