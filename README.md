# PDM project – groep 30 | MPPI door een parkeergarage met voetganger

TU Delft RO47005. How does pedestrian unpredictability affect local planning
in a garage, and how do safety margins, sample count and horizon affect MPPI?

NumPy predicts candidate bicycle trajectories. PyBullet drives one racecar
with the selected command. A deterministic local planner provides a comparison
on the same hand-defined path. Matplotlib produces the figures.

![Original garage with route markings and the car approaching a crossing](docs/evidence/encounter.png)

## Install on Ubuntu

Use Python 3.10+ and a project-local virtual environment. The tested machine
ran Ubuntu 26.04, Python 3.14.4, PyBullet 3.2.7, NumPy 2.5.5, Matplotlib
3.11.2 and Pillow 13.0.0. It already had a cached PyBullet wheel. If pip has
to build PyBullet from source, install the compiler and Python development
headers appropriate to your interpreter. The GUI needs a display with OpenGL.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pip check
python -m unittest discover -v
python validate_dynamics.py --route
```

Run commands from the repository root. Tests use the standard library and
PyBullet DIRECT. The open-loop check writes `results/dynamics.csv`. The `--route` flag
also measures clearance to static obstacles in two complete S0 drives.

## Drive and inspect a run

```bash
python simulate.py --scenario S3 --speed 0.5 --seed 0
python simulate.py --nogui --planner grid --scenario S2 --seed 0
python simulate.py --nogui --planner mppi --scenario S3 --speed 0.5 --seed 0 --snapshot figures/encounter.png
python plots.py
```

The original `python simulate.py` opens the 3D demo. Add `--nogui` for the
same physics without a window. The dashed line marks the reference route.
The live blue trace previews the selected car plan and orange shows the
pedestrian forecast. The window closes at the end of the run. The optional
PNG uses Bullet's fixed-camera software renderer, which omits GUI debug lines.

| Flag | Choice |
|---|---|
| `--scenario` | S0 absent, S1 steady (default), S2 stop, S3 reverse, S4 speed doubles |
| `--planner` | mppi (default) or grid |
| `--seed`, `--speed` | Integer seed and nominal walking speed in m/s, defaults 0 and 0.30 |
| `--samples`, `--horizon` | MPPI sample count and planner lookahead steps |
| `--margin` | Desired extra pedestrian gap in m |
| `--oracle` | Explicitly supply the true future instead of extrapolating observations |

A single run replaces `last_run.npy` and `last_plan.npz`. The first stores
synchronised rows of time, x, y, yaw, speed and pedestrian x, y including
time zero. S0 uses NaN for the absent pedestrian. The second stores the
diagnostic plan's starting row index, selected rollout, forecast and up to
30 sampled rollouts, plus controls, end-of-step pedestrian gaps and planning
times for the entire drive. The trial CSV measures the minimum over physics
substeps, which may be lower. `plots.py` saves trajectory and forecast
figures in PDF and PNG format to `figures/`.

## Evaluate planners headlessly

```bash
# Four-trial smoke test
python run_experiments.py --experiment E1 --scenarios S0 S4 --seeds 0 --speeds 0.5 --output results/check.csv

# Preview counts, then run the combined two-seed pilot and plot it
python run_experiments.py --experiment all --seeds 0 1 --speeds 0.30 0.50 --dry-run
python run_experiments.py --experiment all --seeds 0 1 --speeds 0.30 0.50 --output results/replay.csv
python plots.py --csv results/replay.csv

# Recreate figures directly from the archived pilot
python plots.py --csv docs/evidence/pilot.csv --output figures/pilot

# Count the PDF's speed levels and 20 seeds with the local baseline included
python run_experiments.py --experiment E1 --speeds 0.5 1.0 --seeds {0..19} --dry-run
```

Choose E1 for the planner comparison, E2 for behaviours, E3 for margins,
E4 for one-at-a-time K and N changes, or E5 for an exploratory MPPI oracle
comparison. `all` combines E1–E4. Use `--margins`, `--counts` and
`--horizons` to select extra levels. Each flag takes space-separated values.
The default settings are always included. See `--help` for the full CLI.

The runner writes one row per trial and flushes it immediately. With
`--output results/check.csv` the completed summary is
`results/check_summary.csv`. Use a new filename to keep previous results.
After an interruption, repeat the same command with `--resume`. It validates
the ordered prefix and logged settings before appending. Keep the same code,
dependencies and map because the CSV does not fingerprint them. Explicit
`--overwrite` replaces prior results. Figures use matched trials and identify
the number of joint successes used for travel time.

## Implementation and evidence

| Files | Role |
|---|---|
| `config.py`, `dynamics.py` | Map, bounds, weights and vectorised bicycle prediction |
| `garage_env.py`, `visualization.py` | Vehicle actuation, contacts, clearance, garage and overlays |
| `planning.py`, `mppi.py`, `baseline.py` | Common path and costs, importance sampling, deterministic command grid |
| `pedestrian.py`, `simulate.py` | Scripted behaviour, observation forecasts, measured feedback and termination |
| `run_experiments.py`, `plots.py` | Paired experiments, CSVs, scientific figures |
| `validate_dynamics.py`, `tests/` | Open-loop discrepancies, mathematics and end-to-end checks |

- [Model, cost terms, importance weights and units](docs/mathematics.md)
- [Randomisation, run counts and metric definitions](docs/experiments.md)
- [Validation results, screenshots and limitations](docs/validation.md)
- [Lecturer feedback and implementation checklist](docs/feedback.md)
- [Page-by-page technical issues in the preliminary report](docs/preliminary-review.md)

The collision costs are soft. Both controllers can collide or become stuck.
The grid and MPPI budgets differ. The experiments assume perfect observations,
one scripted pedestrian, a fixed map and forward motion. A two-seed pilot
cannot establish general safety or statistical significance.

The project uses the PyBullet package's BulletClient, plane, racecar URDF
and associated meshes from pybullet_data, with an in-memory chassis collision
addition loaded via a temporary file. NumPy supplies simulation mathematics
and random streams. Matplotlib and Pillow export plots and camera images.
The preliminary report and its course references motivated the MPPI formulation.
