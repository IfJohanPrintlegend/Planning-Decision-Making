# Experimental protocol

## Questions and controls

The target question is how pedestrian unpredictability affects MPPI in this
garage, and how the safety margin, sample count and prediction horizon
influence robustness. Keep the vehicle, map, observations, path and evaluation
threshold fixed. The garage uses simulation units in metres at racecar scale.

| Study | Comparison | Cases by default |
|---|---|---|
| E1 | Default MPPI vs deterministic grid | S0–S4, matched seeds and nominal speeds |
| E2 | Default MPPI by behaviour, with S1 as the moving reference | S0–S4 |
| E3 | MPPI extra gap 0, 0.15, 0.30 m | S1–S4 |
| E4 | MPPI K = 125, 500, 1000 at N = 25, then N = 12, 25, 35 at K = 500 | S1–S4 |
| E5 | Optional, identical MPPI with current-velocity or perfect forecast | S1–S4, preferably targeted to observed conflicts |

The four primary studies share default MPPI results when run with
`--experiment all`. Margins and sample/horizon options add levels to the
default, which is always included. Repeated inputs are deduplicated.
E5 runs separately. The global planning question is held constant.
A change in horizon changes achievable lookahead, computational load and
the number of accumulated stage penalties. A change in K changes the
random sample array dimensions. Treat these as sensitivity tests.

## Pedestrian truth and pairing

The original diagonal intersects the route twice. After trimming the
endpoints, the pedestrian centre moves from approximately (2.471, 0.310)
toward (7.603, 5.366) m. The trimming keeps the 0.20 m cylinder clear of
wall faces. At time zero, advance the start along the diagonal by a draw
from Uniform(0, 0.20) m. Multiply the nominal speed by a draw from
Uniform(0.90, 1.10). For S2–S4, set the change time to the predicted time
to a target crossing plus Uniform(−1.5, 0.5) s, rounded to the closest
0.1 s and bounded below at one step. The distance from the trimmed start
to the target is 2.07 m for nominal speed below 0.40 m/s and 4.25 m
otherwise. This targets encounters at the first and second crossings.
No event depends on what the car actually does.

| Case | Scripted velocity along the diagonal |
|---|---|
| S0 | No pedestrian body, no forecast, one case per seed |
| S1 | Constant until endpoint |
| S2 | Drop to zero at the switch and stay there |
| S3 | Switch sign at the original magnitude |
| S4 | Double the speed instantaneously at the switch |

The velocity changes at the switch time. The position is continuous. Both
endpoints stop the walker. The external pedestrian is a kinematic collision
body, interpolated between successive 0.1 s positions at every physics tick.
There is no reaction to the car. S4 is a step in speed, without a finite
acceleration phase. The measured position and velocity have no sensor delay
or noise.

NumPy's generator receives [seed, 1] for the pedestrian and the integer seed
alone for MPPI. The immutable scenario is reused across settings. The same
seed pairs the relative speed, offset and switch jitter across behaviours.
The grid planner has no random controls. In S0 its repeated seeds measure
timing variation only. Count only the distinct navigation case when estimating navigation uncertainty.
Reusing seeds across speeds also creates dependence. Compare behaviours
**within speed groups** before pooling. Crossing location and speed vary
together, so the two groups do not isolate a causal speed effect.

## Counting trials

Use `python run_experiments.py --dry-run` with the intended flags. The
runner counts the same list that execution consumes. In a full S0–S4
design with R seeds and V distinct speeds, P = 4RV pedestrian cases and
D = R + P default cases. With the levels above, the scheduled counts are

| Study | Expression | 20 seeds, 2 speeds |
|---|---:|---:|
| E1 | 2D | 360 |
| E2 alone | D | 180 |
| E3 alone | 3P | 480 |
| E4 alone | 5P | 800 |
| E1–E4 combined | 2D + 6P | 1320 |
| Optional E5 alone | 2P | 320 |

The PDF's 340 corresponds to one shared S0 per seed plus both forecasts for
all pedestrian cases. See [the review](preliminary-review.md) for other
interpretations. Count S0 separately when selecting a subset. Timing
depends on hardware, K, N and termination. Measure a small run first.

## Rows, outcomes and denominators

- Each trial starts from a fresh settled world. The simulator checks every
  1/240 s for contacts. It latches nonpositive contact distances with
  walls and pillars, and uses both contacts and signed closest-point
  queries for the pedestrian. Tyre contact with the floor is excluded.
  Event times are reported at the end of the enclosing 0.1 s step.
- A physical **collision** ends the trial before checking the goal. The
  individual pedestrian and static flags can both be true. The joint
  collision flag counts such a trial once. The outcome label prioritises
  pedestrian contact in that case.
- **Success** requires the measured rear axle inside the 0.35 m goal
  radius at a control boundary no later than 40 s, with no collision.
  **Timeout** means neither event occurred in 400 steps. These three
  fractions share the denominator of all completed trials in the group
  and sum to one. A process exception interrupts collection. Never treat
  missing rows as timeouts or successes.
- **Minimum clearance** is the smallest signed separation in metres across
  all Bullet car collision links and the cylinder, from initialisation and
  after each physics tick until termination. Negative values mean overlap.
  A **violation** is a minimum below the fixed evaluation gap of 0.10 m.
  It can accompany success, timeout or collision. Varying the cost margin
  does not alter this criterion. S0 leaves both fields blank.
- **Travel time** in seconds exists only on success. **Elapsed time**
  includes failures and measures simulated time until termination.
  Comparison panels use the intersection of scenario, nominal speed and
  seed across settings and average travel only for keys that succeeded
  under every compared setting. They show this count. Check all-trial
  failure rates alongside it. E2 uses matched seed and speed for moving
  scenarios, showing S0 once per seed. The summary CSV groups the raw
  rows by series, scenario, nominal speed, margin, candidate count and
  horizon. Its rates are fractions. Figures display percentages.
- **Planning time** is wall-clock time in milliseconds from the start of
  forecasting through action selection, including NumPy rollouts and
  plan preview computation. World creation, map caching, measurement,
  physics, rendering, recording and sleep are excluded. Rows give the
  within-trial mean, 95th percentile and sum. Figures average the per-trial
  means equally. Compare these with the 100 ms control period and report
  the candidate budget. They do not measure total control-loop latency.

The CSV records the scenario seed, behaviour, nominal and realised speed,
initial position and velocity, switch time, whether a planning call observed
the change, planner and predictor, candidate count, N, timestep, temperature,
noise standard deviations, planning margin, evaluation gap and all outcomes.
Blanks mean inapplicable. CSV series identify default MPPI, grid, margin,
samples, horizon and oracle. The baseline uses neither temperature nor noise.

## Interpretation limits

An oracle changes the future controls and observations. A paired difference
estimates the potential value of perfect foresight under this controller.
It does not uniquely assign blame to a predictor or guarantee better safety.
Keep exploratory cases separate from held-out comparisons. For a larger study,
freeze settings before choosing new test seeds, retain failures, report
uncertainty and inspect paired differences and trajectories. Very few events
or no observed collisions cannot establish a zero population risk.
