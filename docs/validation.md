# Validation log

Run the commands in the [README](../README.md) from the repository root.
These are development checks and an exploratory pilot on one Ubuntu machine.
The archived numbers come from actual PyBullet runs. There was no held-out
test set. Seeds 0 and 1 also featured in development.

## Installation, execution and scene

- The isolated Python 3.14.4 environment on Ubuntu 26.04 installed the
  requirements with a locally cached PyBullet 3.2.7 wheel. The initial
  sandboxed download lacked network access. The approved installation and
  subsequent pip dependency check succeeded. A clean PyBullet source build
  and other Python versions were not tested.
- All **34 unittest checks** passed, including repeated resets, measured
  wheel rotation, steering, wall contact, pedestrian contact followed by
  separation, S0 removal, weighted updates, CLI design counts, resume
  validation, forecast isolation and closed-loop trials.
- The GUI and DIRECT runs of S3, nominal speed 0.50 m/s and seed 0 reached
  B at 23.8 s. The two logs matched exactly for 239 state rows including
  time zero, 238 actions and all end-of-step gaps. The two fixed-camera
  PNGs also matched. The initial GUI implementation made many synchronous
  drawing calls and was terminated before finishing. Batching previews into
  one drawing call per step allowed the full OpenGL run to finish. The image
  below uses the software camera, which does not include live debug points.

| Original garage | Same camera after changes |
|---|---|
| ![Original](evidence/before.png) | ![Updated](evidence/after.png) |

[Crossing frame](evidence/encounter.png) · [Measured path](evidence/trajectory.pdf) ·
[Rollouts, selected plan and reversal forecast](evidence/forecast.pdf)

## Vehicle calibration

`python validate_dynamics.py --route` runs the model and simulator
open-loop from the same observation, without feeding measurements back into
the model. Each manoeuvre lasts 2.0 s and starts at rest. Straight and turn
use +1 m/s², the latter with −0.50 rad steering throughout. Braking switches
from +1 to −2 m/s² after 1.2 s. Position RMSE averages squared Euclidean
errors over 20 successor samples before taking the square root. Signed
errors are Bullet minus Euler, with yaw wrapped.

| Case | Position RMSE (m) | Final position error (m) | Final yaw error (rad) | Final speed error (m/s) |
|---|---:|---:|---:|---:|
| Straight | 0.0346 | 0.0386 | 0.0000 | −0.0018 |
| Turn | 0.0534 | 0.0817 | −0.0412 | +0.0259 |
| Brake | 0.0256 | 0.0013 | 0.0000 | 0.0000 |

[Raw state and command traces](evidence/dynamics.csv). A least-squares
circle fit over the last second gives 0.6025 m for Bullet and 0.5954 m for
Euler. The continuous kinematic radius is 0.5949 m. The original equal-wheel
adapter gave 0.8256 m and a final yaw error of +0.5445 rad in the same
turn. The current controller limits desired speed to 0.8 m/s. The measured
speed in the turn briefly reached 0.8313 m/s. Treat this as model mismatch.
Straight braking displaced the car 0.1589 m from brake onset to the end of
the hold, close to the continuous 0.1600 m. Euler predicts 0.2000 m. The
small final position error partly reflects cancellation of acceleration and
braking errors.

For S0, seed 0, the script also queries every car link against every static
obstacle at each 0.1 s control boundary and evaluates the planning cover
on the same measured poses. Contacts are still checked at 240 Hz.

| Planner | Arrival (s) | Minimum Bullet static gap (m) | Minimum conservative cover gap (m) |
|---|---:|---:|---:|
| MPPI | 24.2 | 0.1083 | 0.0592 |
| Grid | 23.9 | 0.0572 | 0.0042 |

The cover never overestimated free space on those sampled poses. This
supports feasibility in the original garage, without establishing a bound
for every articulated pose between samples. A separate stationary fixture
puts a motionless pedestrian on the first crossing, 2.07 m along the trimmed
diagonal. MPPI reached B without contact. Earlier settings with a stronger
lateral penalty timed out during development.

## Pilot audit

The four-case smoke run (S0/S4, speed 0.50, seed 0, both planners) completed
in 7.2 s. The primary design then scheduled 132 trials with both speed groups
and seeds 0 and 1. The process stopped after trial 44 without a Python
exception. Completed rows were preserved. Serial batches continued from the
verified prefix, with the final batch using the new `--resume` command.
A subsequent audit checked the schedule against the entire CSV, including
the realised pedestrian inputs, planner settings and ordering. All 132
trial keys were unique. Each had exactly one terminal outcome. No trial
was dropped. Across all settings there were 115 arrivals, 9 pedestrian
collisions and 8 timeouts. These totals combine different treatments.

[Primary trial CSV](evidence/pilot.csv) · [Design and denominators](experiments.md)

### E1 and E2

| Planner | Arrivals / 18 | Collisions | Timeouts | Mean minimum gap (m), 16 cases | Matched travel (s), 14 pairs | Mean plan time (ms) |
|---|---:|---:|---:|---:|---:|---:|
| MPPI | 16 | 2 | 0 | 0.135 | 24.09 | 4.78 |
| Grid | 16 | 0 | 2 | 0.116 | 23.97 | 1.17 |

[Planner comparison](evidence/e1_planners.pdf) · [Behaviour comparison](evidence/e2_behaviour.pdf)

Equal arrival rates conceal different failures. Both grid timeouts were in
S1 at 0.50 m/s. Default MPPI reached B in both S0 trials, all four S1 and
all four S4 trials, and three of four trials each in S2 and S3. Both of
its collisions occurred at nominal speed 0.50 m/s with seed 1. The S2
minimum signed gap was about −0.036 mm, near the numerical contact
boundary. It is counted consistently and is sensitive to small model
changes. S3 had about −16.6 mm overlap. The S3 demonstration at seed 0
arrived without contact but violated the 0.10 m evaluation threshold
(minimum 0.0989 m).

### E3 and E4

Each setting below has 16 pedestrian trials. For the [margin comparison](evidence/e3_margin.pdf),
the 11 cases succeeding at **all three margins** contribute travel times.

| Extra gap (m) | Arrivals | Collisions | Timeouts | Violations | Mean minimum gap (m) | Matched travel (s) |
|---|---:|---:|---:|---:|---:|---:|
| 0.00 | 15 | 1 | 0 | 11 | 0.085 | 24.24 |
| 0.15 | 14 | 2 | 0 | 4 | 0.135 | 24.05 |
| 0.30 | 13 | 1 | 2 | 1 | 0.259 | 26.35 |

The largest margin produced fewer threshold violations and slower paired
travel. Collision counts were nonmonotone. The two timeouts at 0.30 m both
involved the slower S2 stop. Extra clearance can block a usable detour.

| Parameter varied | Arrivals | Collisions | Timeouts | Mean plan time (ms) |
|---|---:|---:|---:|---:|
| K = 125 | 14 | 2 | 0 | 2.69 |
| K = 500, N = 25 (shared default) | 14 | 2 | 0 | 4.80 |
| K = 1000 | 14 | 2 | 0 | 7.71 |
| N = 12 | 12 | 0 | 4 | 2.56 |
| N = 35 | 15 | 1 | 0 | 6.60 |

[Sample count](evidence/e4_samples.pdf) · [Horizon](evidence/e4_horizon.pdf)

Planning cost increased with K and N on this machine. A short horizon
produced four timeouts despite zero collisions. Trial counts are too small
to rank settings or claim robustness. Wall timings include normal host load
and cannot be reproduced exactly.

### E5, exploratory

After observing S2 and S3 conflicts, a separate run used both seeds for
these scenarios at nominal speed 0.50 m/s.

```bash
python run_experiments.py --experiment E5 --scenarios S2 S3 --seeds 0 1 --speeds 0.5 --output results/e5.csv
python plots.py --csv results/e5.csv --output figures/oracle
```

[Oracle trial CSV](evidence/oracle.csv) · [Paired oracle figure](evidence/e5_oracle.pdf)

All four constant-velocity outcomes and minimum gaps reproduced the
corresponding primary cases. The oracle arrived in 4/4 versus 2/4, with
mean minimum gaps of 0.126 versus 0.063 m. Only two pairs contributed
travel times. This post-selected subset demonstrates that different
predictions can change outcomes. It does not isolate a unique failure
cause or estimate the effect over the wider scenario distribution.
