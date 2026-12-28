"""One closed-loop garage trial. Use --nogui for PyBullet DIRECT."""
import argparse
import time
from pathlib import Path

import numpy as np

import config as C
from baseline import GridPlanner
from garage_env import GarageEnv
from mppi import MPPI
from pedestrian import SCENARIOS, Pedestrian, generate_scenario, predict_cv
from visualization import Overlay, screenshot


def outcome(state, hit_pedestrian, hit_static, last_step):
    """Check latched physical contacts before arrival, even on the last tick."""
    if hit_pedestrian:
        return "collision_pedestrian"
    if hit_static:
        return "collision_static"
    if np.linalg.norm(state[:2] - C.GOAL) <= C.GOAL_TOL:
        return "goal"
    return "timeout" if last_step else None


def forecast(ped, t, horizon, oracle=False):
    if ped is None:
        return None
    if oracle:
        return np.array([ped.state_at(t + i * C.DT)[0] for i in range(1, horizon + 1)])
    return predict_cv(ped.pos, ped.vel, horizon)


def log_row(t, state, ped):
    return [t, *state, *(ped.pos if ped else (np.nan, np.nan))]


def prepare_trial(case, planner_name="mppi", *, samples=C.K, horizon=None, margin=C.SAFETY_MARGIN,
                  oracle=False):
    """Build fresh participants and the CSV settings used for pairing and resuming."""
    if planner_name == "mppi":
        planner = MPPI(seed=case.seed, samples=samples, horizon=C.N if horizon is None else horizon,
                       margin=margin)
    elif planner_name == "grid":
        planner = GridPlanner(horizon=C.GRID_HORIZON if horizon is None else horizon, margin=margin)
    else:
        raise ValueError(f"Unknown planner {planner_name}")
    ped = None if case.name == "S0" else Pedestrian(scenario=case)
    initial = (*ped.pos, *ped.vel) if ped else (None,) * 4
    is_mppi = planner_name == "mppi"
    settings = dict(
        scenario=case.name, behaviour=SCENARIOS[case.name], seed=case.seed,
        speed_nominal_m_s=case.nominal_speed, speed_m_s=case.speed,
        ped_x_m=initial[0], ped_y_m=initial[1], ped_vx_m_s=initial[2], ped_vy_m_s=initial[3],
        change_s=case.change_time,
        planner=planner_name, predictor="oracle" if oracle else "cv",
        candidates=planner.candidates, horizon=planner.horizon, dt_s=C.DT,
        temperature=planner.temperature if is_mppi else None,
        sigma_a=planner.sigma[0] if is_mppi else None,
        sigma_delta=planner.sigma[1] if is_mppi else None,
        margin_m=planner.margin, eval_gap_m=C.EVAL_GAP)
    return planner, ped, settings


def run_trial(case, planner_name="mppi", *, gui=False, save_log=False, snapshot=None,
              oracle=False, **options):
    """Return one flat record. A fresh world and planner isolate every trial."""
    planner, ped, settings = prepare_trial(case, planner_name, oracle=oracle, **options)
    env = GarageEnv(gui=gui, ped_pos=ped.pos if ped else None)
    try:
        overlay = Overlay(env) if gui or snapshot else None
        state = env.get_state()
        if env.hit_pedestrian():
            raise ValueError("Invalid trial: pedestrian already overlaps the car at reset")
        if save_log:
            log = [log_row(0., state, ped)]
        times, actions, gaps = [], [], []
        # Record a diagnostic plan shortly before the switch. No planner sees the index.
        capture = max(0, round((case.change_time or 6.) / C.DT) - min(8, planner.horizon // 2))
        steps = round(C.T_MAX / C.DT)
        for i in range(steps):
            tick = time.perf_counter()
            prediction = forecast(ped, i * C.DT, planner.horizon, oracle)
            action = planner.plan(state, prediction)
            times.append((time.perf_counter() - tick) * 1000)
            if gui:
                overlay.update(state, planner.trajectory, prediction)
            if i == 0 or i == capture:
                if save_log:
                    plan = dict(index=i, trajectory=planner.trajectory,
                                samples=planner.samples if planner.samples is not None else np.empty((0, 0, 4)),
                                prediction=prediction if ped else np.empty((0, 2)))
                if snapshot and i == capture:
                    screenshot(env, snapshot)
            if ped:
                ped.update(i * C.DT)
            env.apply(action, ped.pos if ped else None)
            state = env.get_state()
            t = (i + 1) * C.DT
            if save_log:
                log.append(log_row(t, state, ped))
                actions.append(action)
                gaps.append(env.clearance() if ped else np.nan)
            status = outcome(state, env.hit_pedestrian(), env.hit_static(), i + 1 == steps)
            if gui:
                time.sleep(max(0., C.DT - (time.perf_counter() - tick)))
            if status:
                if snapshot and i < capture:
                    screenshot(env, snapshot)
                break

        if save_log:
            np.save("last_run.npy", np.array(log))
            np.savez("last_plan.npz", **plan, controls=actions, clearance_m=gaps, plan_ms=times)
        gap = env.min_clearance
        return dict(
            **settings,
            change_observed=int(i * C.DT >= case.change_time) if case.change_time is not None else None,
            outcome=status, success=int(status == "goal"), collision=int(status.startswith("collision")),
            pedestrian_collision=int(env.hit_pedestrian()), static_collision=int(env.hit_static()),
            timeout=int(status == "timeout"), violation=int(gap < C.EVAL_GAP) if ped else None,
            min_clearance_m=gap, elapsed_s=t, travel_s=t if status == "goal" else None,
            steps=len(times), plan_mean_ms=np.mean(times), plan_p95_ms=np.percentile(times, 95),
            plan_total_ms=sum(times))
    finally:
        env.close()


def run(gui=True, scenario="S1", seed=0, speed=C.PED_SPEED, **options):
    case = generate_scenario(scenario, seed, speed)
    row = run_trial(case, gui=gui, save_log=True, **options)
    gap = row["min_clearance_m"]
    clearance = "N/A" if gap is None else f"{gap:.3f} m"
    print(f"{row['planner']} {scenario} seed {seed} | {row['outcome']} after {row['elapsed_s']:.1f} s"
          f" | minimum gap {clearance} | mean planning {row['plan_mean_ms']:.2f} ms")
    return row["outcome"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nogui", dest="gui", action="store_false")
    parser.add_argument("--scenario", choices=SCENARIOS, default="S1")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--speed", type=float, default=C.PED_SPEED, help="nominal pedestrian speed [m/s]")
    parser.add_argument("--planner", dest="planner_name", choices=["mppi", "grid"], default="mppi")
    parser.add_argument("--samples", type=int, default=C.K, help="MPPI samples")
    parser.add_argument("--horizon", type=int, help="prediction steps")
    parser.add_argument("--margin", type=float, default=C.SAFETY_MARGIN)
    parser.add_argument("--oracle", action="store_true", help="give the planner the true future")
    parser.add_argument("--snapshot", type=Path, help="save a fixed-camera PNG during the drive")
    run(**vars(parser.parse_args()))
