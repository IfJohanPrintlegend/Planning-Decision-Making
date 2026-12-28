# Lecturer feedback and implementation checklist

## Starting point and order of work

The audit covered README, requirements, the eight Python modules and the
three-page preliminary report. The initial commits were `033b249` and
`80e326f` on main. The untracked PDF was left in place. The original DIRECT
run installed and hit a static wall at 3.3 s with the fixed acceleration.
The remaining work was ordered by dependency.

1. [x] Preserve the 8 m square garage, original camera, 18 waypoints, colours,
   racecar and cylinder. Verify the existing PyBullet motors and record the
   [original view](evidence/before.png).
2. [x] Verify bounded Euler dynamics, tyre speeds, steering angles, braking,
   state measurement, contact handling and reset. Measure model mismatch.
3. [x] Implement the missing MPPI loop with a shared path and collision
   model. Drive S0 and check stationary, moving and stopping pedestrians.
4. [x] Compare a deterministic local command grid on the same route.
5. [x] Generate paired S0–S4 cases, isolate future information and test
   the information boundary.
6. [x] Align measurements and timestamps, record outcomes, run four smoke
   trials, measure cost, run the two-seed pilot and generate figures.
7. [x] Use the observed conflicts to select a small exploratory oracle check.
   Keep the global path fixed and defer further hyperparameters.
8. [x] Document the mathematics, report discrepancies, test commands,
   results and limitations. The report itself remains a team deliverable.

## Compliance

The starting status refers to commit `80e326f`. The verification references
describe local checks, with evidence in [validation](validation.md).
“Implemented” describes a capability. It does not imply reliable avoidance
under every pedestrian trajectory.

| Lecturer comment | Starting status | Required action | Files involved | Verification | Final status | Optional decision and reason |
|---|---|---|---|---|---|---|
| 1. Explain mathematical terms, especially costs | PDF equations (5)–(14) incomplete, no cost implementation | Define projection, units, gaps, weights, covariance, likelihood correction and update | config.py, planning.py, mppi.py, [mathematics](mathematics.md) | tests/test_planning.py checks known distances, individual costs and the full Gaussian density ratio | Implemented and documented | No additional theoretical derivation needed for the implementation question |
| 2. Use a proper simulator | PyBullet motors and GUI/DIRECT present, no calibration and visual-only chassis | Keep the vehicle, correct motor mapping, validate limits, contacts, resets and model errors | garage_env.py, dynamics.py, visualization.py, validate_dynamics.py | tests/test_dynamics.py, open-loop CSV, S0 static gaps, before/after views | Implemented with measured mismatch | Retained the existing URDF and camera. Only the scripted walker is repositioned |
| 3. Randomise obstacles | One fixed constant-speed walker | Seed position, speed and change time. Reuse scenarios independent of planner draws | pedestrian.py, run_experiments.py | tests/test_scenarios.py and CSV pairing checks | Implemented | Fixed geometry and crossing line keep the local decision problem comparable |
| 4. Consider global RRT | Hand-designed path accepted by lecturer | Verify route feasibility and use it for both planners | config.py, planning.py, validate_dynamics.py | Rounded-turn calculation and two S0 executions | Considered and deliberately deferred | Changing the global route would mix route choice with pedestrian avoidance. The lecturer accepted the fixed path |
| 5. Compare a local planner | No second planner | Add feasible deterministic local candidates, common scores, timing and budget | baseline.py, planning.py, simulate.py, run_experiments.py | Grid minimum test, E1 paired pilot and [figure](evidence/e1_planners.pdf) | Implemented | Constant-control sampling has a transparent finite budget and differs from stochastic sequence averaging |
| 6. Use informative encounters for the oracle | Proposed in PDF only | Isolate true future and compare where incorrect predictions matter | pedestrian.py, simulate.py, run_experiments.py | Future-access test and four paired S2/S3 cases | Implemented as exploratory E5 | Selected after observing conflicts. No extra agents or artificial noise were needed |
| 7. Prioritise key hyperparameters | K, N and temperature constants only | Vary pedestrian margin, K and N one at a time | config.py, run_experiments.py, plots.py | E3–E4 pilot, generated counts and paired panels | Implemented | Temperature and covariance are configurable, held fixed to limit the number of comparisons |
| 8. Define the evaluation metrics | Mixed timestamps, no rates or clearance | Give contacts precedence, separate violations, define denominators and time only planning | garage_env.py, simulate.py, run_experiments.py, plots.py, [protocol](experiments.md) | Outcome, timeout, substep contact, matched-success and resume tests | Implemented | A forecast trace illustrates model error. A new aggregate error metric was unnecessary for the primary question |
| 9. Implement and test standard MPPI | Constant [0.5, 0] command | Sample, propagate, score, normalise, update and shift every tick | mppi.py, dynamics.py, planning.py | Independent weighted-mean and shift test, full S0–S4 runs | Implemented | No algorithmic extension required. Controls use saturation and the documented finite-sample update |

See the [technical review](preliminary-review.md) for precise corrections to
the PDF, including the 340-run ambiguity and the distinction between the
prediction model and execution physics.
