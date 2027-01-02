"""
simulate.py -- HOOFDLOOP VAN ÉÉN RUN
====================================
Elke DT seconden (receding horizon):
  1. meten     : toestand van de auto uit PyBullet, positie en snelheid van de voetgangers
  2. plannen   : predictor + MPPI of DWA kiezen de input (a, delta)   -> pedestrian.py, mppi.py, dwa.py
  3. uitvoeren : voetgangers bewegen, auto rijdt DT verder            -> garage_env.py
  4. checken   : botsing? doel bereikt?

    python simulate.py                                   # MPPI, S3, seed 0, met 3D-venster
    python simulate.py --nogui --planner dwa --scenario S2 --seed 4
    python simulate.py --planner mppi_oracle             # planner kent de echte toekomst
"""
import argparse
import time
import config as C
import numpy as np
from dwa import DWA
from garage_env import GarageEnv
from mppi import MPPI
from pedestrian import ConstantVelocity, Crowd, Oracle
from world import SCENARIOS, make_world, mppi_seed

# naam in de resultaten -> (planner, predictor)
PLANNERS = {"mppi_cv": (MPPI, ConstantVelocity), "mppi_oracle": (MPPI, Oracle), "dwa_cv": (DWA, ConstantVelocity)}
STEPS = int(round(C.T_MAX / C.DT))


def classify(contact, state, last_step):
    """Uitkomst na een regelstap, of None als de run doorgaat. Een botsing gaat voor het doel."""
    if contact is not None:
        return "collision_" + contact["kind"]
    if np.linalg.norm(state[:2] - C.GOAL) <= C.GOAL_TOL:
        return "goal"
    return "timeout" if last_step else None


def collision_details(contact, pedestrians, doubling, log):
    """Gegevens voor de oracle-analyse; NaN als ze niet van toepassing zijn."""
    out = dict(hit_time=np.nan, hit_ped=np.nan, hit_speed=np.nan, hit_passive=np.nan, hit_doubled=np.nan,
               hit_since_switch=np.nan, hit_switch_to_meet=np.nan, hit_dist_at_switch=np.nan)
    if contact is None:
        return out
    out.update(hit_time=contact["time"], hit_speed=contact["speed"])
    if contact["kind"] != "pedestrian":
        return out
    i = contact["index"]
    out.update(hit_ped=i, hit_passive=int(abs(contact["speed"]) < C.V_PASSIVE))
    if doubling:
        q = pedestrians[i]
        out.update(hit_doubled=int(contact["time"] >= q.t_switch), hit_since_switch=contact["time"] - q.t_switch,
                   hit_switch_to_meet=q.t_meet - q.t_switch)
        k = int(np.ceil(q.t_switch / C.DT))
        if k < len(log["state"]):
            out["hit_dist_at_switch"] = float(np.linalg.norm(log["state"][k][:2] - log["peds"][k][i]))
    return out


def run(world, planner_name="mppi_cv", gui=False, on_step=None, **options):
    """Voer één run uit. Geeft (metrics-dict, log-dict). Definities: docs/technische_notities.md."""
    planner_cls, predictor_cls = PLANNERS[planner_name]
    planner, predictor = planner_cls(world.obstacles, seed=mppi_seed(world.seed), **options), predictor_cls()
    crowd = Crowd(world.pedestrians, world.doubling, STEPS + planner.N + 1, world.factor)
    has_peds = len(world.pedestrians) > 0
    env = GarageEnv(world.pillars, len(world.pedestrians), gui)
    try:
        env.draw_reference(world.path.xy)
        x, outcome = env.get_state(), None
        log = dict(state=[x], peds=[crowd.pos[:, 0]], input=[], plan_ms=[], ess=[])
        for k in range(STEPS):
            tic = time.perf_counter()
            predictions = predictor.predict(crowd, k, planner.N) if has_peds else None       # 2. plannen
            u = planner.plan((x, predictions), world.path)
            log["plan_ms"].append(1000 * (time.perf_counter() - tic))
            log["ess"].append(planner.last.get("ess", np.nan))
            if on_step:
                on_step(env, planner, x, crowd.pos[:, k], predictions, k)
            env.draw_plan(planner.last["plan"][:, :2], [] if predictions is None else predictions)
            env.apply(u, crowd.pos[:, k], crowd.pos[:, k + 1])                                # 3. uitvoeren
            x = env.get_state()                                                               # 1. meten
            log["state"].append(x)
            log["peds"].append(crowd.pos[:, k + 1])
            log["input"].append(u)
            if gui:
                time.sleep(max(0.0, C.DT - (time.perf_counter() - tic)))     # op echte snelheid afspelen
            outcome = classify(env.contact, x, k == STEPS - 1)                                # 4. checken
            if outcome:
                break
    finally:
        env.close()
    ms, t = np.array(log["plan_ms"]), len(log["input"]) * C.DT
    metrics = dict(
        outcome=outcome, success=int(outcome == "goal"),
        collision_ped=int(outcome == "collision_pedestrian"),
        collision_static=int(outcome == "collision_static"), timeout=int(outcome == "timeout"),
        d_min=float(env.ped_clearance.min()) if has_peds and np.isfinite(env.ped_clearance).any() else np.nan,
        travel_time=t if outcome == "goal" else np.nan, end_time=t,
        plan_ms_mean=ms.mean(), plan_ms_p95=np.percentile(ms, 95),
        rrt_length=world.rrt_length, path_length=world.path.length, rrt_time=world.rrt_time,
        smooth_time=world.smooth_time, redraws=world.redraws,
        encounters=int((env.ped_clearance < C.ENCOUNTER_DIST).sum()) if has_peds else np.nan,
        progress=planner.s / world.path.length, ess_median=np.median(log["ess"]),
        **collision_details(env.contact, world.pedestrians, world.doubling, log))
    log = {key: np.array(value) for key, value in log.items()}
    log.update(pillars=world.pillars, path=world.path.xy,
               t_switch=np.array([q.t_switch for q in world.pedestrians]))
    return metrics, log


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Eén run van de parkeergarage-simulatie")
    ap.add_argument("--nogui", action="store_true", help="zonder 3D-venster")
    ap.add_argument("--planner", choices=PLANNERS, default="mppi_cv")
    ap.add_argument("--scenario", choices=SCENARIOS, default="S3")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    metrics, _ = run(make_world(args.scenario, args.seed), args.planner, gui=not args.nogui)
    for key, value in metrics.items():
        print(f"{key:20s} {value:.3f}" if isinstance(value, float) else f"{key:20s} {value}")
