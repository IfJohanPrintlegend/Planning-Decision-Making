# Preliminary report technical review

This audit compares the three pages of `PDM_preliminary_report.pdf` with
`main` at `80e326f`. The PDF was untracked at inspection. The findings below
describe that snapshot. See the [README](../README.md) for reproduction
commands and the [mathematical notes](mathematics.md) for implementation choices.

## A. Garage dimensions and feasibility

**Page 3, IV, Environment, and page 2, Fig. 1.** The placeholders for garage
size and lane widths obscure the tightest turns. From `config.py` and
`GarageEnv._build_garage`, the clear floor is 8 × 8 m. The outer walls extend
another 0.10 m on each side. The five interior walls extend 0.05 m beyond
their centre lines at both sides and ends. The three pillars have radius
0.20 m and centres (2.40, 6.16), (3.76, 2.68), (6.88, 1.24) m. Away from
the vertical walls and pillars, the horizontal partitions at y = 3.12 and
5.68 m leave widths of 3.07, 2.46 and 2.27 m where both partitions span the
same x coordinate. The start bay exit is only 3.07 − 2.05 = 1.02 m wide.
Report local clearances alongside overall dimensions.

The original 18 waypoints span 21.507 m from (0.56, 0.64) to (7.44, 7.44) m.
Their sharp vertices cannot be tracked exactly. At wheelbase 0.325 m and
maximum steering 0.50 rad, the rear axle needs at least
`0.325 / tan(0.50) = 0.595 m` turning radius. A rectangular envelope extending
0.41 m forward and 0.17 m sideways sweeps an outer radius of about 0.868 m
at full lock. The closest interior wall corners to the original polyline are
near (1.71, 4.75) and (4.59, 6.99) m, only 0.298 and 0.295 m away.

An independent geometric check gives a feasible rounding of the original
route. This is a way to check the layout, separate from the planner.

1. Use 0.70 m radius turns (steering magnitude 0.435 rad). From the north-facing
   start, follow a short clockwise arc about (1.26, 0.64) to approximately
   (0.564526, 0.719475), tangent towards waypoint two at (0.72, 2.08).
2. At each interior vertex, trim `0.70 tan(|heading change| / 2)` metres from
   each adjacent segment and join with a tangent arc. At least 0.204 m of
   straight segment remains between successive turns, rounded to the nearest mm.
3. Sample the resulting lines and arcs at ≤1 mm spacing up to entry into
   the 0.35 m goal disc. Cover a test rectangle spanning [−0.06, 0.41] m
   longitudinally and ±0.17 m laterally with nine equally spaced discs
   including both ends, radius `hypot(0.17, 0.47/16)` m. Subtract that radius
   from the nearest distance of each disc centre to wall boxes and pillar
   surfaces. The minimum sampled gap is about 0.12 m.

This checks one idealised swept footprint. Verify closed-loop S0 execution
and measured clearances separately because steering lag and slip can use up
that space.

## B. Experimental count

**Page 3, IV, Scenarios and Experiments.** The statement “340 runs” depends
on the treatment of S0. The original `run_experiments.py` contained a
docstring only. With 20 seeds, four pedestrian behaviours and two speeds,
there are 160 pedestrian trials per planner and predictor combination.

| Interpretation of the proposal | Runs |
|---|---:|
| One MPPI predictor, S0 once per seed | 20 + 160 = 180 |
| MPPI and oracle, sharing S0 | 20 + 2 × 160 = 340 |
| Repeat S0 for both predictors once per seed | 2 × 180 = 360 |
| Repeat even S0 at both speeds for both predictors | 5 × 2 × 20 × 2 = 400 |

S0 has neither a pedestrian speed nor an oracle advantage. Count the local
baseline separately. Derive totals from the actual trial list, state whether
default runs are reused across analyses and reconcile completed CSV rows
with planned cases. The new E1–E5 labels differ from the PDF's E1–E2.

## C–F. Equations, execution and evaluation

| PDF location | Original implementation and risk | Correction or verification |
|---|---|---|
| **C**, pp. 1–2, II-A, III-A (7)–(10), III-B | The text describes a rectangle while (9) uses unspecified circle centres. `mppi.py` returned a fixed [0.5, 0] command. None of the proposed costs ran. | Define the projection, arc length, lateral error, footprint offsets, surface gap, margin, collision indicators and every coefficient with units. Count radii exactly once. Check static and pedestrian penalties separately. Disclose any extra control or terminal terms. |
| **D**, p. 2, III-A (5)–(6), (11)–(14) | The nominal array existed, but sampling, likelihood correction, weighting, updating and shifting were absent. Clipping a Gaussian changes its distribution. The text also uses N for both waypoints and horizon and “S(Wk)” for weights. | Distinguish the raw Gaussian proposal, bounded physical controls and the reference distribution. Define the likelihood ratio for the sampled variables. Distinguish the unconstrained tilted distribution from its Gaussian approximation. Give the finite-sample normalisation and warm start. Use separate symbols for horizon and waypoint count. |
| **E**, pp. 1–3, abstract, II-B, II-D, III-D, IV | `dynamics.step` implements bounded forward Euler at 0.1 s. The actual car already used PyBullet wheel and steering motors over 24 substeps. It had identical wheel speed targets, unbounded incoming commands and no evidence for instantaneous steering or zero slip. The stock URDF has a visual chassis with collision shapes on wheels and sensors. | Separate the planar predictor from 3D execution. Validate rear-axle state readout, command bounds, chassis coverage and measured motion under identical straight, turning and braking inputs. For reference, braking from 0.8 m/s at −2 m/s² takes 0.4 s and 0.16 m continuously versus 0.20 m under the original forward Euler update. |
| **F**, p. 2, II-C and p. 3, IV | `pedestrian.py` only walked at 0.30 m/s to an endpoint. Its 0.20 m disc overlaps the start-side wall by 0.01 m and the final wall by 0.09 m. The diagonal intersects the nominal vehicle route twice, near (3.94, 1.76) and (5.50, 3.29) m. The proposed 0.5 and 1.0 m/s may pass before the car arrives. | Keep the diagonal, constrain endpoints, vary start, speed and switch time with recorded seeds, and verify encounter timing. Pair identical pedestrian realisations across treatments. Record whether a planned change occurred before termination. |
| **F**, pp. 1, 3, I, III-D, IV, V-a/b | No baseline or oracle existed. Comparing global path generators would confound local avoidance. Even a perfect forecast can change the car's future state and subsequent plans. | Hold the path fixed for both local planners. Give normal prediction only current observations. Use an oracle only for informative paired cases and interpret it as evidence of potential improvement from information. Avoid attributing each crash to one cause. |
| **F**, p. 3, III-D, IV, V-c/d | `simulate.py` logged the old car pose with the new time and pedestrian pose. It checked the old pose for arrival and checked contacts only after the last substep. `plots.py` drew one trace. No rates, clearance or timing were computed. | Synchronise measurements, retain any contact, check collision before goal and separate timeout. Keep the evaluation threshold fixed across margins. Use every trial for rates and compare travel times on matched successes with counts. Separate planner timing from rendering and report candidate budgets, K and horizon. |

**Page 3, VI.** Revisit the AI-use statement for the later submission.
The preliminary statement covers writing assistance. Record assistance with
code, testing and analysis accurately and identify the team's own verification.
