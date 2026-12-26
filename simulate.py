"""
simulate.py -- HOOFDLOOP VAN ÉÉN RUN
====================================
Elke DT seconden (receding horizon):
  1. meten     : toestand van de auto uit PyBullet halen
  2. plannen   : MPPI kiest de input (a, delta)           -> mppi.py
  3. uitvoeren : voetganger beweegt, auto rijdt DT verder  -> pedestrian.py, garage_env.py
  4. checken   : botsing? doel bereikt?
Na afloop: resultaat in de terminal + logboek in last_run.npy (plot: python plots.py)

    python simulate.py            # met 3D-venster
    python simulate.py --nogui    # zonder venster
"""
import sys
import time
import numpy as np
import config as C
from garage_env import GarageEnv
from pedestrian import Pedestrian
from mppi import MPPI


def run(gui=True):
    env, ped, planner = GarageEnv(gui), Pedestrian(), MPPI()
    t, status, log = 0.0, "timeout", []
    while t < C.T_MAX:
        x = env.get_state()                 # 1. meten: (x, y, theta, v)
        u = planner.plan(x)                 # 2. plannen: (a, delta)   [nu nog placeholder]
        ped.update(t)                       # 3. voetganger één stap verder
        env.apply(u, ped.pos)               #    auto rijdt DT verder in PyBullet
        t += C.DT
        log.append([t, *x, *ped.pos])       # logboek: t, x, y, theta, v, ped_x, ped_y
        if gui:
            time.sleep(C.DT)                # alleen met venster: op echte snelheid afspelen
        # 4. checken
        if env.hit_pedestrian():
            status = "collision_pedestrian"; break
        if env.hit_static():
            status = "collision_static"; break
        if np.linalg.norm(x[:2] - C.GOAL) < C.GOAL_TOL:
            status = "goal"; break
    env.close()
    print(f"status: {status}  na {t:.1f} s")
    np.save("last_run.npy", np.array(log))
    return status


if __name__ == "__main__":
    run(gui="--nogui" not in sys.argv)
