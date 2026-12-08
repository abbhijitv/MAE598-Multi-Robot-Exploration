# Simulation Methodology

The project has three distinct validation settings: the original capped Python exploration simulator, the separate uncapped continuous theoretical ODE, and Robotarium's safety-filtered unicycle simulator. Their states, horizons, constraints and evidence must not be interchanged. The 18 original exploration runs and 16 Robotarium runs make 34 comparative simulations; theoretical and auxiliary safety trials are separate.

## 1. Configurations and geometry

| Setting | Current `Config()` | Saved original report experiments |
| --- | --- | --- |
| Workspace; grid | 20 × 20; 0.25 unit | Same |
| Default / tested team sizes | 5 / 3, 5, 8 | Same tested sizes |
| Body / exploration radius | 0.2 / 2.5 units | Same |
| Robot / obstacle interaction radius | 4 / 2 units | Same |
| Robot / obstacle gain | 2 / 0.50 | 2 / 0.35 |
| Discovery radius / gain | 5 / 1.2 | Same |
| Mass / damping | 1 / 1.5 | Same |
| Speed / acceleration caps | 1.5 / 3 | Same |
| Regularizer; maximum boundary sample spacing | $`10^{-6}`$; 0.5 unit | Same |
| Timestep; horizon | 0.05 s; 60 s | Same |
| Configuration seed | 600 | 598, except specified seed trials |
| Circular obstacles `(x,y,r)` | (9,7,1.5), (11,13,1.5), (15,5,1.5) | (9,7,1.5), (11,13,2), (15,6,1.3) |

`main.py` independently defaults to seed 598. Explicit `--seed 600` matches `Config()`; specifying seed 598 alone does not restore the historical obstacle layout or gain. The [historical experiment configuration](../Results/experiments/experiment_config.json) and per-run parameter records are authoritative for the saved results. Legacy parameter names in saved JSON are preserved and handled by the replay code.

The [workspace diagram](../Results/workspace_model.png) uses seed 598 with the current default obstacle geometry. It defines geometry and sensing; it is not a claim that the historical coverage statistics used that obstacle configuration.

## 2. Initialization, information and numerical update

`initial_positions` uses NumPy's seeded generator and rejection sampling. For the first 5,000 attempts, centers are sampled from a left-side cluster spanning 12–28% of workspace width and 38–62% of height. Later attempts use the feasible workspace rectangle. Valid proposals respect wall, obstacle and pair body clearances. A successful final placement on attempt 10,000 is accepted; unsuccessful placement raises an error rather than silently changing the scenario. Initial exploration velocities are zero.

`run_pair` generates a common valid initial state and supplies matching copies to both controllers. The controllers share physical settings, repulsion, dynamics, limits, geometry and coverage evaluation; discovery additionally uses its private exploration history and occupancy lookahead. Maps do not communicate. Sensing is ideal, without occlusion, noise or localization error.

The original update order is:

1. Sense the initial state; count time-zero coverage.
2. Compute finite-range repulsion and, for discovery, the nearest eligible target attraction.
3. Compute damped acceleration and cap its Euclidean norm.
4. Update velocity, cap its norm and form proposed displacement.
5. Compute the common swept-disk first-contact fraction, shorten all moves when needed and reset velocities on a safety stop.
6. Sense and log the new state.

This is velocity-first semi-implicit Euler with a separate global safeguard. The nominal per-step travel cap is 0.075 unit at the default timestep, but swept checks remain necessary for contact and simultaneous robot motion. Continuous disk geometry is distinct from the center-classified coverage grid. Safety stops are exceptions to the ordinary acceleration-change cap. See [robot motion](../Code/robots.py), [environment](../Code/environment.py), [simulation](../Code/simulation.py) and [independent validation](../Code/validation.py).

## 3. Original experiment matrix

The [saved results table](../Results/experiments/all_results.csv) has 22 rows: 11 paired category entries using 18 distinct simulations, or nine unique paired physical configurations. The five-robot original-layout seed-598 pair is reused across categories. Reuse flags and reference records prevent duplicate runs from being counted as independent trials.

| Category | Cases |
| --- | --- |
| Team size | 3, 5, 8 robots; original layout; seed 598 |
| Environment | Original, open, cluttered; 5 robots; seed 598 |
| Initialization | Seeds 598, 42, 123, 2026, 7; 5 robots; original layout |

Open means no circular obstacles. Historical clutter adds (7,3,1), (6.5,16.5,1), (14.5,16.5,1), (16.5,11,1), (11,2.5,1) to the historical original layout. Fresh suites instead extend the current default circles. There are no room/doorway, map-sharing, noise, deliberately dispersed-start or gain-sweep experiments in this matrix.

Every full run spans 60 seconds at 0.05 s, including 1,201 states. The five-second smoke pair is a separate command check. This is not a full factorial design: count and environment comparisons use one seed each, while the five-robot original case has five-seed statistics.

## 4. Metrics and statistical interpretation

Coverage counts the union of free grid-cell centers sensed at recorded states. It includes time zero and is cumulative. The primary historical pair starts at 13.5680907877%, not zero, because the robots immediately sense their surroundings.

Threshold times are first sampled times at or above 50%, 75% and 90%, without interpolation. Unreached thresholds remain blank with a “not reached” status. An NR marker is not a measured completion time.

Team travel sums consecutive center displacements over all robots. Collision checks use closest approach throughout each linear update interval; pair endpoint checks alone would miss crossings. The logs distinguish collisions from safety interventions.

The CSV's `coverage_gain_pp` is the within-run change $`C(T)-C(0)`$. Between-controller improvement is $`C_D(T)-C_B(T)`$. Compute differences from unrounded values, then round for display. Five-seed standard deviations use denominator $`n-1`$.

| Five-seed measure | Baseline | Discovery |
| --- | ---: | ---: |
| Mean final coverage (%) | 23.5246995995 | 93.9485981308 |
| Sample SD (percentage points) | 0.478277 | 6.551932 |
| Mean team travel (units) | 11.495293 | 174.289628 |

The mean paired coverage improvement is 70.4238985314 percentage points, displayed as **70.42**. Subtracting the rounded means instead gives 70.43; that is not the correct rounding order. The mean travel ratio is 15.1618261, displayed as 15.16. Distance is not a measurement of energy consumption.

Cross-layout percentages have different free-space denominators, and team counts change initial coverage and aggregate travel. Neither these comparisons nor five seeds establish universal superiority, significance over arbitrary maps, or hardware performance.

## 5. Stored evidence and safe reproduction

Canonical folders retain parameters, coverage and state CSVs, compressed grids and summaries. Discovery records also retain private maps, targets and safety events. The [summary statistics](../Results/experiments/summary_statistics.csv) and [paired comparisons](../Results/experiments/paired_comparisons.csv) are public. Additional execution-audit JSONs exist locally; they are not required imports or universally available public files.

From the repository root, use fresh destinations:

```sh
python Code/main.py --controller baseline --seed 600 --output Results/baseline_repeat
python Code/main.py --controller discovery --seed 600 --output Results/discovery_repeat
python Code/main.py --controller discovery --seed 600 --duration 5 --output Results/discovery_check --no-animation
python Code/experiments.py --short --output Results/experiments_check
python Code/experiments.py --output Results/experiments_repeat
python Code/comparison.py Results/experiments_repeat
```

These commands use current defaults, not historical report parameters. `main.py` protects nonempty outputs; its default historical destinations are therefore unsuitable for new runs. Experiment creation also protects existing run folders. The comparison command can overwrite figures in its chosen suite, so it should point to the newly generated suite.

To replay the complete saved historical suite and write its new verification report separately:

```sh
python Code/experiments.py --verify --output Results/experiments --verification-output /tmp/mae598_historical_replay_new.json
```

This restores saved configurations and checks histories, coverage, grids, targets, private maps, safety events, paired settings and summary statistics. It does not regenerate the canonical result files. There is no CLI switch that makes a fresh experiment suite use the old configuration automatically.

The existing historical video helper can replay the primary pair entirely in memory without exporting plots or videos:

```sh
python - <<'PY'
import sys
from pathlib import Path
sys.path.insert(0, 'Code')
from render_videos import historical_runs
historical_runs(Path.cwd())
PY
```

To render separate historical videos:

```sh
python Code/render_videos.py --output Videos/historical_repeat
```

It restores historical parameters and starts, checks the complete saved trajectories and coverage, renders H.264 MP4s, probes the streams and decodes the files. It refuses existing MP4 destinations without its explicit `--overwrite` option and refuses output under `Results/`. That overwrite option is unnecessary for reproduction into new destinations.

These interfaces were exercised during fresh-installation reproduction of commit `3b7f24abca42f9c08c15a215022f3d00950db853`: all 18 historical Python runs passed replay verification, including maps, states, metrics and sample statistics. Separate core and Robotarium environments were used. The audit regenerated valid figures/videos into fresh destinations; no protected historical outputs changed. This later Markdown correction does not rerun those simulations or relabel their tested commit.

## 6. Theoretical and Robotarium validation are separate

The one-robot and two-robot theory runs use DOP853 without caps or resets, 20-second horizons and 2,001 recorded states. Their explicitly specified perturbations do not use randomized placement. See the [single-robot proof](Single_Robot_Equilibrium_Verification.md) and [interacting derivation](../Results/theoretical_validation_multi_robot/mathematical_derivation.md).

Robotarium uses 99 seconds at 0.033 s, different body geometry, a virtual velocity reference, unicycle mapping and centralized safety filtering. Its eight pairs and five-seed open-layout statistics are described in [Robotarium validation](Robotarium_Validation.md). Do not substitute its coverage, travel in metres or reference-energy diagnostic for the original model's results.

## 7. Presentation and provenance

The approved workspace, travel-distance and two-robot recovery PNGs were updated separately for report readability. They are 600-DPI, 3.5-inch-wide exports. Current historical plotting code still generates the earlier layouts: it does not reproduce the added workspace distance annotation or the exact new horizontal/triptych layouts. The temporary standalone renderer remains local and is not a public dependency. Preserving it as a new executable script requires separate approval.

Do not run `Code/workspace_model.py` merely to inspect the model: its entry point writes the published workspace PNG. Read the existing figure or call its figure factory with a separate output in an approved rendering workflow. The original comparison and theory entry points likewise should use fresh destinations.

Historical manifests retain the hashes of the versions recorded when those checks were executed. Later authorized comments, README edits and presentation-only figures can change bytes without changing numerical evidence. They should not be retroactively relabeled as the earlier versions. The [verification document](Research_and_Implementation_Verification.md) records this distinction.

Research foundations and software attribution are in the [model document](Mathematical_Model_Development.md#references-and-attribution) and [README](../README.md#research-references-attribution-and-ai-disclosure). ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16).
