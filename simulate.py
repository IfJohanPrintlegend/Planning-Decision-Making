"""
simulate.py -- HOOFDLOOP VAN ÉÉN RUN
====================================
Elke DT seconden (receding horizon):
  1. meten     : toestand van de auto uit PyBullet halen, positie/snelheid voetganger meten
  2. plannen   : MPPI of DWA kiest de input (a, delta)     -> mppi.py, dwa.py
  3. uitvoeren : voetganger beweegt, auto rijdt DT verder  -> pedestrian.py, garage_env.py
  4. checken   : botsing? doel bereikt?
Na afloop: resultaat in de terminal + logboek in last_run.npy (plot: python plots.py)

    python simulate.py                                  # MPPI, S1, met 3D-venster
    python simulate.py --nogui --planner dwa --scenario S3 --speed 1.0 --seed 4
    python simulate.py --oracle                         # planner kent de echte toekomst
"""
import argparse
import time
from dataclasses import asdict
import numpy as np
import config as C
from dwa import DWA
from garage_env import GarageEnv
from mppi import MPPI
from pedestrian import BEHAVIOURS, Pedestrian, make_scenario, predict_constant_velocity
from reference_path import ReferencePath

PLANNERS = {"mppi": MPPI, "dwa": DWA}
LOG_COLUMNS = "t x y theta v ped_x ped_y a delta".split()


def run(scenario, planner, oracle=False, gui=False, on_step=None):
    """Voer één run uit. Geeft (metrics-dict, log-array). Definities: docs/technische_notities.md."""
    has_ped = scenario.behaviour != "S0"
    env, ped, path = GarageEnv(gui, with_pedestrian=has_ped), Pedestrian(scenario), ReferencePath()
    env.ped_pos = ped.pos
    env.draw_reference(path.xy)
    outcome, log, plan_times, pred_errors = "timeout", [], [], []
    min_ped = min_static = np.inf
    impact_speed = np.nan
    steps = int(round(C.T_MAX / C.DT))
    for k in range(steps):
        x = env.get_state()                                              # 1. meten
        prediction = None
        if has_ped:
            truth = ped.true_future(planner.N)
            prediction = truth if oracle else predict_constant_velocity(ped.pos, ped.vel, planner.N)
            pred_errors.append(np.linalg.norm(prediction - truth, axis=1).mean())
        tic = time.perf_counter()
        u = planner.plan((x, prediction), path)                          # 2. plannen
        plan_times.append(time.perf_counter() - tic)
        if on_step:
            on_step(env, planner, x, ped.pos, prediction, k * C.DT)
        env.draw_plan(planner.last["plan"][:, :2], prediction)
        ped.update()                                                     # 3. uitvoeren
        env.apply(u, ped.pos)
        x = env.get_state()
        log.append([(k + 1) * C.DT, *x, *(ped.pos if has_ped else (np.nan, np.nan)), *u])
        min_ped, min_static = min(min_ped, env.min_ped_clearance), min(min_static, env.min_static_clearance)
        if gui:
            time.sleep(max(0.0, C.DT - (time.perf_counter() - tic)))     # op echte snelheid afspelen
        if env.hit_pedestrian():                                         # 4. checken
            outcome, impact_speed = "collision_pedestrian", x[3]
            break
        if env.hit_static():
            outcome = "collision_static"
            break
        if np.linalg.norm(x[:2] - C.GOAL) < C.GOAL_TOL:
            outcome = "goal"
            break
    env.close()
    ms = 1000 * np.array(plan_times)
    metrics = dict(
        **asdict(scenario), planner=planner.name + ("_oracle" if oracle else ""),
        K=planner.K, N=planner.N, lam=getattr(planner, "lam", np.nan), d_safe=planner.cost.d_safe,
        outcome=outcome, success=int(outcome == "goal"),
        collision_ped=int(outcome == "collision_pedestrian"),
        collision_static=int(outcome == "collision_static"), timeout=int(outcome == "timeout"),
        impact_speed=impact_speed,
        min_ped_clearance=min_ped if has_ped else np.nan,
        margin_violation=int(has_ped and min_ped < C.D_EVAL), min_static_clearance=min_static,
        time=len(log) * C.DT, travel_time=len(log) * C.DT if outcome == "goal" else np.nan,
        prediction_error=np.mean(pred_errors) if has_ped else np.nan,
        plan_ms_mean=ms.mean(), plan_ms_p95=np.percentile(ms, 95), plan_ms_max=ms.max())
    return metrics, np.array(log)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Eén run van de parkeergarage-simulatie")
    ap.add_argument("--nogui", action="store_true", help="zonder 3D-venster")
    ap.add_argument("--planner", choices=PLANNERS, default="mppi")
    ap.add_argument("--scenario", choices=BEHAVIOURS, default="S1")
    ap.add_argument("--speed", type=float, default=C.PED_SPEED, help="nominale loopsnelheid [m/s]")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--dsafe", type=float, default=C.D_SAFE, help="veiligheidsmarge planner [m]")
    ap.add_argument("--oracle", action="store_true", help="geef de planner de echte toekomst")
    args = ap.parse_args()
    metrics, log = run(make_scenario(args.scenario, args.seed, args.speed),
                       PLANNERS[args.planner](seed=args.seed, d_safe=args.dsafe), args.oracle, not args.nogui)
    np.save("last_run.npy", log)
    for key, value in metrics.items():
        print(f"{key:22s} {value:.3f}" if isinstance(value, float) else f"{key:22s} {value}")
