# Starter kit: Fuel-Optimal Landing with Lossless Convexification

This kit contains everything you need for the project: the simulators, the benchmarks, the evaluation code and
skeleton files. The project description is `docs/Questions.pdf`. The short note `docs/DPP_primer.pdf` explains
how to write a CVXPY problem with parameters so that it can be solved many times quickly (Question 3.1).

## Installation

Python 3.10 or newer. Box2D needs the SWIG compiler (`conda install swig` or `apt install swig`).

```
pip install -r requirements.txt
```

## What is where

| File | Content | Questions |
|---|---|---|
| `lander/params.py` | the parameters of the lander (masses, thrust, fuel use) | all |
| `lander/lcvx.py` | the convex guidance problem `LanderSOCP`, the time-of-flight search, the two-stage guidance | 3.1, 3.2 |
| `lander/nonconvex.py` | the nonconvex baseline: SLSQP on the original problem (complete) | 3.1 |
| `lander/pointmass.py` | the point-mass simulator and Benchmark B1 | 3 |
| `lander/env.py` | the rigid-body simulator: Gymnasium's LunarLander with a fuel tank, wind and hazards | 4, 5 |
| `lander/controllers.py` | the cascade controller | 4 |
| `lander/scenarios.py` | the B2 conditions and the ten scenarios of the challenge | 4, 5 |
| `lander/evaluate.py` | runs a policy on B2 or on the challenge scenarios | 4, 5 |
| `lander/wind.py` | the known wind model and the online gust estimator `GustEstimator` (complete) | 5 |
| `lander/geometry.py`, `lander/plot.py` | helpers for hazards and plots | 5 |
| `submissions/` | the baselines and the submission template | 4, 5 |
| `models/ppo_fuel_lander.zip` | the PPO agent (trained with `scripts/train_rl_baseline.py`) | 4 |

Every place where you must write code raises `NotImplementedError` with the number of the question (for example `"Question 3.1"` or `"Question 4"`). The questions build on each
other: the controllers of Question 4 use your convex problem of Question 3.

## Reproducing Question 3

Run these commands from the project root, where `run_q3.py`, `plot_q3.py` and
`lander/` sit next to one another. Q3 only needs `requirements-q3.txt`; it does
not require Box2D or the PPO dependencies. The saved experiments used Python
3.13.9; exact numerical package versions are pinned and recorded in the JSON
summaries. Solve times depend on the computer and are retained from the original
runs, rather than replaced when regenerating plots.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-q3.txt
.\.venv\Scripts\python.exe run_q3.py --case all
.\.venv\Scripts\python.exe plot_q3.py --case all
```

On Linux/macOS, use `.venv/bin/python` instead of `.venv\Scripts\python.exe`.
`--case a`, `--case b` and `--case b1` select individual experiments. Use
`run_q3.py --output path` and `plot_q3.py --results path --output path` to write
a new run without replacing the saved reference data. Plotting reads saved data
and performs no optimization or LaTeX generation.

### Q3.1: minimum-fuel guidance

`lander/lcvx.py` implements the supplied TODOs for the DPP-compliant SOCP,
time-dependent parameters and coarse-grid/golden-section time search.
`scripts/run_q3.py` runs Case A with N=40, 25 coarse flight times, a 0.02 s
refinement tolerance and the relative-gap certificate at 1e-4. It simulates both
provided actuation modes, saves fuel on the same 25-point grid plus the selected
optimum, and compares N=20 SOCP solves against the supplied SLSQP baseline at
the same fixed flight time. SLSQP uses 12 initial thrust sequences with seed 0.

The Case A figure contains the trajectory and glide cone, nodal physical thrust
and both limits, the relaxation gap, and fuel versus flight time. The recorded
reference is approximately 2.9054 s and 155.55 g of planned fuel. The comparison
reports common physical fuel units, first/cached SOCP solves and all SLSQP runs;
its timings exclude the time search. The supplied baseline and SOCP use different
interval discretizations, so their small fuel difference is not an exact
continuous-time global-optimality gap.

### Q3.2: minimum-landing-error guidance

Case B starts at (-6, 9) m with velocity (-6, 0) m/s and 0.17 kg of fuel.
The runner searches for a pad-center plan with certification filtering disabled
and evaluates another 121 flight times. These failed sampled solves are numerical
evidence of infeasibility, rather than a proof over every continuous horizon.

Stage 1 minimizes horizontal miss over flight time; Stage 2 fixes that selected
time and minimizes fuel with miss at most d_star + 1 mm. Both retain ground,
zero terminal velocity and the glide cone anchored at the actual touchdown.
This experiment uses a 0.0002 s refinement tolerance (our numerical choice;
the planner default remains 0.02 s) and checks search sensitivity with a 65-point
grid. The reference is d_star=2.490315 m, t=3.643069 s and Stage 2 fuel=169.992 g.
The actual Stage 2 miss includes the allowed 1 mm margin.

### Q3.3: Benchmark B1

`scripts/benchmark_q3.py` calls the unchanged supplied `run_b1` on all 20 cases,
first with certification disabled and then enabled. Each case attempts minimum
fuel, falling back to the two-stage planner if no accepted pad plan is found.
Both modes use N=40, 25 coarse times and 0.02 s refinement. Cases 17?19 share
certified reference errors computed with 0.0002 s refinement for identical
landing-success thresholds.

The supplied landing flag checks position and velocity separately from thrust
and glide violations. Its acceleration-mode simulator applies T=m*u even below
the engine minimum. Consequently, 20/20 simulated landings with certification
disabled can coexist with lossy, physically inadmissible thrust. The saved run
has 17 such plans; with certification enabled all 20 pass the relative-gap test.
Small between-node violations remain recorded. Guidance timing includes search
and fallback, excluding simulation and reference setup; the first case includes
compilation. The illustrated lossy case is case 4, selected by the largest
thrust violation in the supplied uncertified simulation.

### Saved results and figures

| Files in `results/q3/` | Contents |
|---|---|
| `case_a_summary.json`, `case_a.npz` | settings, versions, optimum, nodal residuals, both simulator trajectories and solver comparison |
| `case_a_search.csv`, `case_a_fuel_profile.csv` | time-search evaluations and plotted fuel samples |
| `case_a_simulation.csv`, `case_a_solver_comparison.csv` | terminal errors, physical violations and all matched solver runs |
| `case_b_summary.json`, `case_b.npz` | both optimization stages, chosen tolerance, search comparison and simulation |
| `case_b_search.csv`, `case_b_pad_sweep.csv` | minimum-error search and numerical pad-center infeasibility sweep |
| `b1_certified.csv`, `b1_uncertified.csv` | all 20 official B1 results per mode, certificates, physical violations, fuel and timings |
| `b1_summary.json`, `b1_trajectories.npz`, `b1_searches.csv` | settings/reference errors, aggregate results, all planned/simulated trajectories and search evaluations |

The scientific plotting implementation is `scripts/plot_q3.py`, called through
`plot_q3.py`. It produces PDF figures and PNG previews in `figures/q3/`, including
`q3_case_a_report` and `q3_b1_report_column`, the figures used for Q3. The saved
reference PDFs are included. The B1 certificate plot uses separate dots for each
case; the force-geometry panel explains the relaxed cap. No report-building
scripts or LaTeX dependencies are needed to regenerate these figures.

The written report is maintained separately in the Overleaf project.

## Reproducing Question 4

The three required methods in `lander/controllers.py` implement the initial
time search, shrinking-horizon replanning and PD tracking. The simulator,
attitude/terminal controllers, benchmark conditions and both supplied baselines
are unchanged. Install the full `requirements.txt` for Box2D and the provided
PPO runtime; the PPO model is already included in `models/` and is evaluated
without retraining.

Run the policies one after another from the project root. Each command evaluates
all five B2 conditions on the same 100 seeds, 5000 through 5099, giving 500
episodes per policy and 1500 episodes in total. These are the commands and
thread settings used for the recorded results:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
New-Item -ItemType Directory -Force results/q4 | Out-Null
$env:OMP_NUM_THREADS = "1"
$env:MKL_NUM_THREADS = "1"
$env:OPENBLAS_NUM_THREADS = "1"
.\.venv\Scripts\python.exe -m lander.evaluate --policy lander.controllers:make_cascade --benchmark b2 --n 100 --processes 2 --out results/q4/cascade_b2.json
.\.venv\Scripts\python.exe -m lander.evaluate --policy submissions/baseline_heuristic.py --benchmark b2 --n 100 --processes 2 --out results/q4/heuristic_b2.json
.\.venv\Scripts\python.exe -m lander.evaluate --policy submissions/baseline_ppo.py --benchmark b2 --n 100 --processes 2 --out results/q4/ppo_b2.json
```

Use a different `--out` path to retain the saved reference runs. Each JSON
contains all 500 episode records and the supplied evaluator's overall and
per-condition summaries. `results/q4/experiment.json` records the commands,
versions, execution settings and source/model hashes used for these runs.
`b2_comparison.csv` and `summary.json` contain the derived comparisons.

The recorded success counts are 495/500 for the cascade, 391/500 for the
heuristic and 348/500 for PPO. Interpret the evaluator's metrics as follows:

- `fuel_success` averages main-engine use over successful episodes only, in
  equivalent seconds at full thrust. Multiply by `1000 * P.alpha * P.F = 80`
  to obtain grams, as displayed in the report and comparison CSV. Successful
  seed subsets differ between policies.
- `policy_ms` is the mean of the per-episode average `act` time in milliseconds.
  It includes online optimization and excludes policy construction/model loading
  and physics. Timings depend on the machine; saved values are the original
  measurements. Running policies sequentially avoids competition between them.
- Failure categories are the supplied evaluator's outcomes. Their counts can be
  recomputed directly from the raw `episodes` arrays.

The supplied `lander.evaluate.summarize` function recomputes the official
summaries from the raw episode records. No report-building tools are needed to
run or inspect B2.

## Question 5: final Codabench submission

The report-aligned v8 controller is in `nikola_q5/`. Upload
`nikola_q5/dist/submission.zip`, which contains `submission.py`, its helper
modules and data, and the complete implemented `lander/` package at the ZIP
root. Rebuild it with `python nikola_q5/scripts/make_submission_zip.py`.
The [Q5 README](nikola_q5/README.md) describes the controller and its saved
training, ablation and validation results.

The rebuilt ZIP was tested from a fresh extraction on the public split:
100/100 successful landings, mean score 82.676 and mean policy time
2.75 ms per step on the local machine. Run the same test from an extracted
copy of the ZIP with
`python -m lander.evaluate --policy submission.py --split public`.

### Earlier Q5 candidate (retained for reproducibility)

The repository-root `submission.py` is an earlier Q5 entrypoint; its implementation is
`lander/challenge.py`. It uses the Q3 SOCP and Q4 attitude/throttle components
without changing their defaults, the provided simulators, or the evaluator.
The same public-geometry/state-dependent policy is used on all ten scenarios.

The controller combines footprint-inflated visibility routing,
sequential convex separating constraints, known wind/shear and gust estimation,
thrust smoothing, a convex barrier safety filter, and an alignment/descent
controller. It uses the engine-off convex hull and realizes subminimum average
thrust with legal pulses. The uncertainty clearance is based on a finite
reaction-time acceleration envelope. The improved version uses 1.65 times the
stated gust standard deviation, raised to 3 times in a narrow approach corridor identified
from public geometry. These are local design margins, not guaranteed bounds
over an entire Gaussian flight. It descends faster inside a clear corridor,
targets the pad centre when a direct horizontal path is clear, and returns
from terminal descent to alignment if a gust carries it out of the corridor.
Soft safety slacks, approximate attitude/shear models and discrete-time actuation mean this is not
a certified whole-episode collision guarantee.

Run reproducible component ablations on at least 20 training seeds per map:

```powershell
$env:OMP_NUM_THREADS = "1"
$env:MKL_NUM_THREADS = "1"
$env:OPENBLAS_NUM_THREADS = "1"
python run_q5.py --split train --n 20 --variant all --processes 4 --output results/q5_candidate_recovery
python run_q5.py --split validation --n 20 --processes 4 --output results/q5_candidate_recovery
python run_q5.py --split train --n 30 --seed-start 400 --processes 4 --output results/q5_holdout_reproduced
```

The training batch uses seeds 0--19; the separate validation batch uses
100--119, also from the allowed training pool. Each JSON records its seeds,
policy hashes, execution settings, all episode records and the official
per-scenario score/success/hazard/runtime summaries. The ablations disable
uncertainty tightening or rock/no-fly-zone avoidance one at a time. Terrain
and vehicle footprint handling are retained. Private leaderboard seeds are
never used or accessed. Freeze the policy before evaluating the public split.

`python plot_q5.py --run results/q5_candidate_recovery/public_package.json --output figures/q5_improved` replays a recorded failure
with the matching policy version and plots the planned versus flown motion.
It saves the numerical trajectories and replay details along with PDF/PNG
figures. It does not change the policies or the official evaluator.

Build this earlier candidate with `python package_q5.py`. This writes
`output/submissions/q5_improved_submission.zip`, containing only `submission.py`
and the complete Python source in `lander/`; it excludes experiments, plots,
PPO weights, tests, report tooling, caches and credentials. A separate manifest
records the source and archive hashes. Extract the ZIP into a fresh folder and
run the public evaluation there before uploading.

Frozen candidate, evaluated using the exact upload ZIP:

| Batch | Episodes | Success | Hazard | Mean score |
|---|---:|---:|---:|---:|
| Full, training 0--19 | 200 | 200/200 | 0 | 77.92 |
| No uncertainty tightening, same seeds | 200 | 200/200 | 0 | 78.51 |
| No rock/zone avoidance, same seeds | 200 | 122/200 | 78 | 28.71 |
| Full, validation 100--119 | 200 | 200/200 | 0 | 77.95 |
| Full, independent training holdout 400--429 | 300 | 300/300 | 0 | 77.88 |
| Full, public split from extracted ZIP | 100 | 99/100 | 0 | 77.26 |

The improved package averaged 4.02 ms per step locally; its slowest episode
averaged 6.83 ms. The one public failure was an S10 exit through the right map
boundary with fuel remaining. Its planned and replayed trajectories are in
`figures/q5_improved/failure_S10_1008_full.pdf`; the physical replay can differ
slightly from the recorded episode. The soft safety filter does not formally
guarantee rigid-body tracking or map containment. The no-tightening ablation
scored slightly higher on the tested training seeds, without a hazard
difference there; the added margin has no demonstrated aggregate safety benefit
in that batch. Narrow-corridor clearance is kept as a design buffer for rarer
disturbances.

`python run_q5.py --summarize --output results/q5_candidate_recovery` regenerates
the improved per-scenario comparison. Its `experiment.json` and
`public_package_manifest.json` bind the results to the archive SHA256. The
current source was frozen before the final public package test; private seeds
were not accessed.

```
# Question 5: train seeds (as many as you like) and the public seeds of the leaderboard
python -m lander.evaluate --policy submissions/submission_template.py --split train --n 20
python -m lander.evaluate --policy submissions/submission_template.py --split public

# Watch your controller fly: one animated GIF per scenario in the folder gifs/
python -m lander.evaluate --policy submissions/submission_template.py --scenarios S05 --gif
python -m lander.evaluate --policy lander.controllers:make_cascade --benchmark b2 --scenarios storm --seed 7 --gif
```

With `--gif`, nothing is scored: the command records one episode per scenario (the first seed of the chosen split,
or the seed given with `--seed`) and saves it as `gifs/<policy>_<scenario>_seed<seed>.gif`. The animation shows the
wind arrow, the fuel gauge and the pad. Use `--gif my_folder` to choose another folder.

A policy is a Python file with a function `make_policy(spec)` that returns an object with the methods `reset()`
and `act(obs, info)`. You may only use `obs`, `info["state"]`, `info["t"]` and `spec`.

## Team registration and Question 5 submission

The course announcement and code walkthrough clarify the submission rules below.
The [Codabench competition](https://www.codabench.org/competitions/18638/) is live;
the leaderboard closes on **3 December 2026 at 23:59 CET**.

### Register the team

- Open the course's `Book.xlsx` registration spreadsheet using an EPFL email.
- Claim the lowest available Group ID, starting from the top; do not overwrite
  an occupied group row.
- Enter every team member's full name and SCIPER next to that Group ID.
- Create and register **one Codabench account for the entire team**. Include the
  claimed Group ID in its username, for example `lausanne_Group1`.
- Make every team submission through that same account.

### Package and test the policy

Start `submission.py` from `submissions/submission_template.py`. Upload a ZIP
containing **both `submission.py` and our complete `lander/` folder**, plus any
helper modules. The server's provided package does not contain our implemented
Q3/Q4 guidance and controller code, so do not rely on it to supply those changes.
The expected archive structure is:

```text
submission.py
lander/
    __init__.py
    lcvx.py
    controllers.py
    ...
```

Before uploading, test the final policy from the extracted v8 ZIP on the public leaderboard seeds:

```powershell
python -m lander.evaluate --policy submission.py --split public
```

The announcement's `lander. Evaluate` contains a spacing/capitalization typo;
the installed module is `lander.evaluate`.

### Ranking and controller rules

- At most **5 submissions per day**, evaluated on **10 public seeds per scenario**.
- Final ranking uses the **last successful submission**, rerun on **30 secret
  seeds per scenario** after the deadline. It does not select the best earlier
  public result automatically; leave the best intended policy as the last
  successful submission.
- Use **convex optimization and model-based control** for the Q5 policy; no RL
  or neural-network policies.
- The only permitted inputs are `obs`, `info["state"]`, `info["t"]`, and `spec`.
  Do not access simulator internals or seeds.
- Average runtime must be **at most 50 ms per step**. Episodes exceeding that
  limit score zero. This applies to the runtime policy, not offline Q3 experiments.
- Submit early to check that the ZIP runs correctly on the server. Avoid tuning
  specifically to the public seeds.

The Moodle project submission is separate: it contains the report, video and
code, as specified in `docs/Questions.pdf`.
