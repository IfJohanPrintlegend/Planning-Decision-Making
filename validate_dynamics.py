"""Compare open-loop bicycle rollouts with independent PyBullet executions."""
import argparse
import csv
from pathlib import Path

import numpy as np

import config as C
from dynamics import step
from garage_env import GarageEnv


BRAKE_STEP = round(1.2 / C.DT)


def manoeuvres():
    """Two seconds in the start bay. Right turns leave room for the front bumper."""
    straight = np.tile([C.A_MAX, 0.0], (round(2.0 / C.DT), 1))
    turn, brake = straight.copy(), straight.copy()
    turn[:, 1] = -C.DELTA_MAX
    brake[BRAKE_STEP:, 0] = C.A_MIN
    return {"straight": straight, "turn": turn, "brake": brake}


def compare(controls):
    """Start from the same observation. Never re-anchor the prediction to the car."""
    env = GarageEnv(gui=False, ped_pos=None)
    try:
        measured = [env.get_state()]
        predicted = [measured[0]]
        for u in controls:
            predicted.append(step(predicted[-1], u))
            env.apply(u, None)
            if env.hit_static():
                raise RuntimeError("Wall contact invalidates this open-loop comparison")
            measured.append(env.get_state())
        return np.array(predicted), np.array(measured)
    finally:
        env.close()


def turn_radius(states):
    """Least-squares circle fit to rear-axle positions over the last second."""
    xy = states[-round(1.0 / C.DT) - 1:, :2]
    # ||p||² = 2 p · center + (r² - ||center||²)
    design = np.column_stack((2 * xy, np.ones(len(xy))))
    fit, _, rank, _ = np.linalg.lstsq(design, (xy**2).sum(axis=1), rcond=None)
    if rank < 3:
        raise ValueError("A straight trajectory has no finite turning radius")
    return np.sqrt(fit[2] + fit[:2] @ fit[:2])


def brake_distance(states):
    """Displacement from onset of braking to end of the stationary hold."""
    return np.linalg.norm(states[-1, :2] - states[BRAKE_STEP, :2])


def validate(output):
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["case", "t_s", "a_m_s2", "delta_rad",
                         "model_x_m", "model_y_m", "model_yaw_rad", "model_v_m_s",
                         "bullet_x_m", "bullet_y_m", "bullet_yaw_rad", "bullet_v_m_s"])
        for name, controls in manoeuvres().items():
            predicted, measured = compare(controls)
            # At t > 0 the logged control was applied over [t-DT,t].
            for i, (model, actual) in enumerate(zip(predicted, measured)):
                u = controls[i - 1] if i else ("", "")
                writer.writerow([name, i * C.DT, *u, *model, *actual])
            error = measured - predicted
            yaw_error = (error[-1, 2] + np.pi) % (2 * np.pi) - np.pi
            print(f"{name:8}  position RMSE {np.sqrt(np.mean((error[1:, :2]**2).sum(axis=1))):.4f} m"
                  f"  final position error {np.linalg.norm(error[-1, :2]):.4f} m"
                  f"  final yaw error {yaw_error:+.4f} rad"
                  f"  final speed error {error[-1, 3]:+.4f} m/s")
            if name == "turn":
                print(f"  Radius [m]  continuous {C.L / np.tan(C.DELTA_MAX):.4f}"
                      f"  Euler {turn_radius(predicted):.4f}  Bullet {turn_radius(measured):.4f}")
            if name == "brake":
                print(f"  Braking [m]  continuous {C.V_MAX**2 / (-2 * C.A_MIN):.4f}"
                      f"  Euler {brake_distance(predicted):.4f}  Bullet {brake_distance(measured):.4f}")


def validate_route():
    """Check S0 with actual articulated geometry at every control boundary."""
    from baseline import GridPlanner
    from mppi import MPPI
    from planning import clearances
    from simulate import outcome

    for planner in (MPPI(seed=0), GridPlanner()):
        env = GarageEnv(gui=False, ped_pos=None)
        try:
            states, gaps = [], []
            steps = round(C.T_MAX / C.DT)
            for i in range(steps + 1):
                state = env.get_state()
                states.append(state)
                gaps.append(min(point[8] for body in env.static_ids
                                for point in env.physics.getClosestPoints(
                                    env.car, body, 2 * C.GARAGE_SIZE)))
                status = outcome(state, False, env.hit_static(), i == steps)
                if status:
                    break
                env.apply(planner.plan(state), None)
            cover, _ = clearances(np.array(states), None)
            print(f"{type(planner).__name__} S0 {status} at {i*C.DT:.1f} s, "
                  f"minimum static gap {min(gaps):.4f} m (Bullet), "
                  f"{np.min(cover):.4f} m (disc cover), "
                  f"maximum cover overestimate {max(0., np.max(cover - gaps)):.4f} m")
            if status != "goal":
                raise RuntimeError("The reference route was not completed")
        finally:
            env.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("results/dynamics.csv"))
    parser.add_argument("--route", action="store_true", help="also measure S0 static gaps")
    args = parser.parse_args()
    validate(args.output)
    if args.route:
        validate_route()
