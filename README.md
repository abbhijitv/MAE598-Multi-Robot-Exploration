# Distributed Multi-Robot Exploration Using Coverage and Discovery-Based Control

**Abbhijit Venkatachalam · Arizona State University**<br>
**MAE 598: Multi-Robot Systems · Fall 2026 · Individual project**

## Project overview

A team of mobile robots explores a bounded, obstacle-filled workspace, motivated by inspection of an unfamiliar warehouse within known floor-plan bounds. Repulsive potential fields spread the robots but can leave them at rest while substantial free space remains unexplored. This project adds attraction toward the nearest eligible unexplored location in each robot's private map and evaluates the resulting coverage and travel trade-off.

The contribution is a selected model adaptation, implementation, comparison and mathematical analysis. It includes a capped second-order Python simulator, matched baseline/discovery experiments, general continuous-baseline energy and local-stability proofs, a certified interacting equilibrium and an additional Robotarium unicycle validation. It does not reproduce a complete published algorithm or introduce potential fields or unexplored-space attraction as new concepts.

In the saved five-robot Python comparison, baseline and discovery reach **24.1322% and 99.3158% coverage** at 60 s. The five-seed mean improvement is **70.42 percentage points**, accompanied by about **15.16 times** the mean total travel. In the five-robot open Robotarium case, coverage reaches **23.5781% and 99.2031%** at 99 s. The theoretical guarantees concern the specified continuous baseline; the discovery results are empirical.

<img src="Results/discovery/trajectories.png" width="560" alt="Historical five-robot discovery trajectories around three circular obstacles">

*Historical discovery trajectories: private-map attraction sustains exploration after repulsion-only deployment would stop. These paths use the saved historical configuration, not the current default obstacle layout.*

**Navigation:** [Features](#key-features) · [Model](#mathematical-model) · [Assumptions](#model-assumptions-and-parameters) · [Theory](#theoretical-analysis) · [Methods](#experimental-methodology) · [Results](#experimental-results) · [Figures](#figures-and-visual-demonstrations) · [Videos](#simulation-videos) · [Files](#repository-structure) · [Install](#installation-and-environment-setup) · [Reproduce](#running-and-reproducing-the-project) · [Tests](#testing-and-verification) · [Documentation](#technical-documentation) · [Limitations](#limitations-and-future-work) · [References and disclosure](#research-references-attribution-and-ai-disclosure).

## Key features

- Distributed nominal potential-field decisions using finite-range robot and obstacle repulsion.
- Damped second-order virtual dynamics, seeded valid initialization and speed/acceleration norm limits.
- Private exploration maps without map exchange or team-coverage feedback.
- Nearest eligible known-free/private-unexplored targets and normalized discovery attraction.
- Distinct exploration sensing and occupancy-lookahead ranges, with explicit ideal-sensing assumptions.
- Centralized swept-disk simulation safeguards and independent geometric collision checks.
- Matched experiments across team sizes, layouts and initialization seeds.
- General energy/invariance analysis, an earlier one-robot example and a rationally certified interacting two-robot equilibrium.
- Optional official Robotarium simulation, projected-point mapping and centralized barrier filtering.
- Saved configurations, numerical histories, tests, scientific figures and five simulation videos.

## Mathematical model

The detailed derivations abbreviate the report's robot/obstacle radii and gains as $`R_r=R_{\mathrm{rr}}`$, $`R_o=R_{\mathrm{obs}}`$, $`k_r=k_{\mathrm{rr}}`$ and $`k_o=k_{\mathrm{obs}}`$. The report's eligible pool $`U_i(t)`$ is $`\mathcal A_i(t)`$ below. The [notation and equation map](docs/Research_and_Implementation_Verification.md#9-final-report-equation-traceability) defines the remaining equivalences.

For position $`x_i\in\mathbb R^2`$, velocity $`v_i`$, virtual mass $`m`$ and damping $`b`$:

```math
\dot x_i=v_i,\qquad m\dot v_i=F_i-bv_i.
```

The project regularizes the literature-inspired repulsive force from a neighboring robot or sampled boundary point $`p`$:

```math
f_k(x_i,p)=k\frac{x_i-p}{\lVert x_i-p\rVert^3+\epsilon},\qquad d_{ij}=\lVert x_i-x_j\rVert.
```

Self-interaction is excluded. With fixed obstacle/wall sample set $`\mathcal P`$,

```math
F_{\mathrm{rr},i}=\sum_{j\ne i,\ d_{ij}\le R_r}f_{k_r}(x_i,x_j),\qquad F_{\mathrm{obs},i}=\sum_{p\in\mathcal P,\ \lVert x_i-p\rVert\le R_o}f_{k_o}(x_i,p).
```

Circle perimeters and walls are sampled at intervals of at most 0.5 unit. These are unweighted point sums; sampling density affects force strength. The baseline uses $`F_{\mathrm{base},i}=F_{\mathrm{rr},i}+F_{\mathrm{obs},i}`$.

For discovery, let $`\mathcal A_i(t)`$ contain cell centers privately known to be free, not privately explored and within discovery radius $`R_d`$. When this set is nonempty,

```math
q_i^{*}=\underset{q\in\mathcal A_i(t)}{\mathrm{arg\,min}}\lVert q-x_i\rVert,\qquad F_{\mathrm{target},i}=k_d\frac{q_i^{*}-x_i}{\max\left(\lVert q_i^{*}-x_i\rVert,\epsilon\right)}.
```

The discovery controller uses $`F_{\mathrm{disc},i}=F_{\mathrm{base},i}+F_{\mathrm{target},i}`$. An empty candidate set gives zero attraction. Exact ties use grid row/column order; targets are selected again each step. This is the singleton, inverse-distance-weighted specialization of the project's initial weighted-sum family with constant scaling. It is not Liu and Lyons' full exploration force. Setting $`k_d=0`$ reproduces baseline motion.

<img src="Results/workspace_model.png" width="420" alt="20 by 20 workspace with seed-598 robot positions, circular obstacles, inter-robot distance d14 and sensing ranges">

*The approved workspace diagram uses current default circles and seed 598. The double-headed indicator connects the centers of robots 1 and 4, with $`d_{14}=\lVert x_1-x_4\rVert`$. Exploration radius is 2.5, robot interaction radius is 4, obstacle interaction radius is 2 and discovery/occupancy radius is 5 units; the three circular ranges shown are centered on robot 1.*

Let $`G_f`$ be the free grid-cell centers and $`E(t)`$ the union explored at recorded states. The main metrics are

```math
C(t)=100\frac{|E(t)|}{|G_f|},\qquad \Delta C=C_D(T)-C_B(T),\qquad t_\alpha=\min\{t_k:C(t_k)\ge\alpha\},\qquad D=\sum_{i=1}^N\sum_{k=1}^K\lVert x_i(t_k)-x_i(t_{k-1})\rVert.
```

Coverage is cumulative and includes sensing at time zero. Thresholds are 50%, 75% and 90%, sampled without interpolation; unreached thresholds are explicitly marked. Between-controller $`\Delta C`$ is in percentage points and differs from the CSV's within-run gain $`C(T)-C(0)`$. Safety measurements distinguish collisions, boundary violations and safety interventions. See [complete model development and source distinctions](docs/Mathematical_Model_Development.md).

## Model assumptions and parameters

Robots are disks in a bounded 2D workspace with static circular obstacles. They know their own poses and common bounds/grid coordinates. Occupancy is classified within 5 units, while only free cell centers within 2.5 units count as explored. This longer occupancy lookahead is an added modeling assumption; sensing is noise-free and has no occlusion. Private maps persist without communication, so teammates can re-explore the same area.

| Parameter | Current `Config()` default | Saved historical Python report configuration |
| --- | --- | --- |
| Workspace / grid side | 20 × 20 / 0.25 unit | Same |
| Robots / body radius | 5 / 0.2 unit | Same primary case; counts 3/5/8 tested |
| Exploration / occupancy radius | 2.5 / 5 units | Same |
| Robot / obstacle interaction radius | 4 / 2 units | Same |
| Robot / obstacle gain | 2 / **0.50** | 2 / **0.35** |
| Discovery gain | 1.2 | Same |
| Mass / damping | 1 / 1.5 | Same |
| Speed / acceleration cap | 1.5 / 3 | Same |
| Regularizer / maximum boundary sample spacing | $`10^{-6}`$ / 0.5 unit | Same |
| Duration / timestep | 60 / 0.05 s | Same |
| Seed | **600** | **598**, except other seed trials |
| Circles `(x,y,r)` | (9,7,1.5), (11,13,1.5), (15,5,1.5) | (9,7,1.5), (11,13,2), (15,6,1.3) |

`main.py` independently defaults to seed 598. Explicit seed 600 matches `Config()`; seed selection alone does not restore historical gains and obstacles. The [saved experiment configuration](Results/experiments/experiment_config.json) and per-run JSONs preserve the settings that actually produced the report results.

The small bodies, local ranges, finite timestep and positive damping provide a manageable indoor-exploration abstraction. Gains are selected simulation parameters, not optimal or physically calibrated values. A nominal maximum step is 0.075 unit, but continuous swept checks are still used. The Euler simulator caps acceleration, updates/caps velocity and advances position; a common first-contact fraction can shorten all moves and reset all velocities. Those global safety stops are exceptions to the ordinary acceleration-change cap. Ideal sensing and localization limit any hardware interpretation.

## Theoretical analysis

For the damped continuous baseline with conservative potential forces, define the exact compatible radial potential

```math
\phi_{k,R}(r)=k\int_r^R\frac{s}{s^3+\epsilon}\,ds,\qquad 0\le r\lt R.
```

```math
\phi_{k,R}(r)=0,\qquad r\ge R.
```

Count each unordered robot pair once:

```math
U(X)=\sum_{i\lt j}\phi_{k_r,R_r}(\lVert x_i-x_j\rVert)+\sum_i\sum_{p\in\mathcal P}\phi_{k_o,R_o}(\lVert x_i-p\rVert),\qquad E=U+\frac m2\lVert V\rVert^2.
```

On a smooth collision-free region with fixed active interaction sets, the unchanged baseline force is $`-\nabla U`$. The energy identity is

```math
\dot E=-b\lVert V\rVert^2=-b\sum_i\lVert v_i\rVert^2\le0.
```

**Property 1:** on a nonempty compact positively invariant subset of that smooth domain, LaSalle gives approach to the equilibrium set. This result is general in $`N`$, but its invariant-domain assumptions must be established for the trajectory in question.

**Property 2:** if $`\nabla U(X^{*})=0`$ and the Hessian is positive definite at the equilibrium, a sufficiently small smooth collision-free ball has bounds $`\alpha I\preceq\nabla^2U\preceq\beta I`$. Relative energy $`W=U-U(X^{*})+m\lVert V\rVert^2/2`$ gives a compact invariant sublevel for $`0\lt c\lt \alpha\rho^2/2`$. Strong convexity isolates the equilibrium, and LaSalle establishes local asymptotic stability. The [complete general proofs](docs/General_Theoretical_Analysis.md) include the Taylor estimates, first-exit argument and zero-dissipation invariant set.

The [earlier one-robot verification](docs/Single_Robot_Equilibrium_Verification.md) uses a 3 × 3 square, gain 0.35 and equilibrium (1.5,1.5). Its Hessian is approximately $`0.8005295I`$; bounds $`0.36I\preceq H\preceq1.47I`$ on radius 0.01 support an invariant sublevel of $`1.2\times10^{-5}`$. [The certificate](Results/theoretical_validation/equilibrium_certificate.json) and [saved summary](Results/theoretical_validation/summary.json) preserve that separate result. Its local research-note provenance field remains historical; the new public document supplies the exposition.

The final interacting example uses two robots in a **3 × 2 workspace**, gain 0.35 and equilibrium near $`(a^{*},1)`$, $`(3-a^{*},1)`$. Rational bisection brackets $`a^{*}`$ between approximately 0.7701250686740875 and 0.7701250686759949; exact fractional endpoints and opposite endpoint force signs are in the certificate.

| Interacting certificate quantity | Value |
| --- | --- |
| Equilibrium representatives | (0.770125068675,1), (2.229874931325,1) |
| Positive collective eigenvalues, approximately | 0.850314, 1.792552, 2.136265, 4.364453 |
| Hessian Lipschitz bound | 276 |
| Collective position-ball radius | 0.001 |
| Hessian bounds on that ball | $`0.574I\preceq H\preceq4.641I`$ |
| Invariant energy sublevel / position-boundary lower bound | $`1.435\times10^{-7}`$ / $`2.87\times10^{-7}`$ |
| Initial energy upper bound | $`6.87227\times10^{-8}\lt c`$ |

The construction includes robot-pair coupling and verifies collision clearances and fixed interactions throughout the ball. The [canonical two-robot derivation](Results/theoretical_validation_multi_robot/mathematical_derivation.md), [equilibrium certificate](Results/theoretical_validation_multi_robot/equilibrium_certificate.json), [parameters](Results/theoretical_validation_multi_robot/parameters.json), [history](Results/theoretical_validation_multi_robot/fixed_field_history.csv) and [checks](Results/theoretical_validation_multi_robot/summary.json) provide the full calculations and supporting evidence. No competing two-robot proof document is introduced.

DOP853 perturbation trajectories support the analysis; they are not mathematical proofs or interval-enclosed ODE solutions. The general theorem is not a global convergence, complete-coverage or discovery stability guarantee. Hard cutoffs, target switching, changing maps, caps, Euler stepping and safety resets prevent automatic transfer to the full simulators.

## Experimental methodology

| Validation setting | Actual matrix | Horizon and dynamics |
| --- | --- | --- |
| Original Python comparison | 18 runs / 9 unique pairs; counts 3/5/8; original/open/cluttered layouts; five seeds | 60 s, 0.05 s; capped second-order semi-implicit Euler with swept safeguards |
| Robotarium comparison | 16 runs / 8 unique pairs; counts 3/5/8; open/obstacle layouts; five seeds | 99 s, 0.033 s; unicycle motion, projected-point mapping and safety filtering |
| Theoretical validation | Earlier one-robot and final interacting two-robot perturbations, separate from the 34 comparative runs | 20 s; uncapped continuous baseline integrated with DOP853 |

Original category tables contain 11 pair entries, or 22 rows, because overlapping configurations refer to the same canonical runs. Robotarium also counts the primary open case once despite overlap between size and seed studies. Neither design is a full factorial study.

Each controller pair receives identical physical parameters and initial states. Original five-seed trials use the historical original layout; Robotarium five-seed trials use the open layout. Sample standard deviations use $`n-1`$. Detailed methods are in [simulation methodology](docs/Simulation_Methodology.md) and [Robotarium validation](docs/Robotarium_Validation.md).

Robotarium 2.1.0 is pinned at `2b1b6136a242c164e53081b794ebf10d904cbaae`. It maps the 20 × 20 workspace to 1.8 × 1.8 m at 0.09 m/unit, enlarges body radius to 0.095 m and uses wider seeded starts. Planar references are capped at 0.08 m/s, mapped through a point 0.03 m ahead of the axle and constrained by native wheel limits. The official QP handles projected pair/boundary safety; the additional common swept guard handles body/wall/circle contact. These accommodations preclude exact geometric or dynamic similarity to the original simulator. They are local simulations, not hardware experiments.

## Experimental results

All original results below use the saved historical configuration. Statistics and differences are calculated before rounding.

| Primary five-robot Python metric | Baseline | Discovery |
| --- | ---: | ---: |
| Initial coverage (%) | 13.5681 | 13.5681 |
| Final coverage at 60 s (%) | 24.1322 | 99.3158 |
| Total team travel (units) | 10.6240 | 173.7809 |
| First 50% / 75% / 90% crossing (s) | Not reached | 15.80 / 30.50 / 41.00 |

The final coverage difference is **75.1836 percentage points**. Baseline stops gaining coverage as finite-range repulsive forces vanish or balance and damping removes motion. Discovery continues exploring through its history-dependent objective. This observation does not certify the original five-robot endpoint as an isolated stable equilibrium.

| Robots, historical original layout / seed 598 | Baseline coverage (%) | Discovery coverage (%) |
| --- | ---: | ---: |
| 3 | 15.8712 | 78.0708 |
| 5 | 24.1322 | 99.3158 |
| 8 | 38.0674 | 98.9820 |

| Layout, five robots / seed 598 | Baseline coverage (%) | Discovery coverage (%) |
| --- | ---: | ---: |
| Original | 24.1322 | 99.3158 |
| Open | 22.6250 | 96.3281 |
| Cluttered | 24.7034 | 84.7348 |

| Five-seed original-layout statistic | Baseline | Discovery |
| --- | ---: | ---: |
| Mean final coverage (%) | 23.5247 | 93.9486 |
| Sample SD (percentage points) | 0.4783 | 6.5519 |
| Mean team travel (units) | 11.4953 | 174.2896 |

The mean paired improvement is **70.42 percentage points** and the mean travel ratio is **15.16**. The seeds are 598, 42, 123, 2026 and 7. Discovery reaches only 82.7103% for seed 7, and five robots slightly outperform eight in the tested original case. Greater coverage therefore does not establish monotonic scaling or universal superiority. No direct energy-consumption or energy-efficiency metric was measured.

All nine unique original pairs favor discovery final coverage, with zero recorded collision intervals and zero safety interventions in the 18 runs. [Paired results](Results/experiments/all_results.csv), [five-seed statistics](Results/experiments/summary_statistics.csv) and [paired comparisons](Results/experiments/paired_comparisons.csv) retain the evidence, including unfavorable cases.

| Robotarium open layout / seed 598 | Baseline coverage (%) | Discovery coverage (%) |
| --- | ---: | ---: |
| 3 robots | 14.4375 | 73.5625 |
| 5 robots | 23.5781 | 99.2031 |
| 8 robots | 37.8594 | 99.8281 |

Across five five-robot open seeds, mean coverage is **23.8969 ± 0.2861%** versus **98.9500 ± 0.5167%** (mean ± sample SD). Obstacle-case coverage is **25.1335% versus 98.0140%**. In the primary open pair, travel is **0.1858 m versus 19.4663 m**; minimum swept center separation is approximately **0.2793 m versus 0.2759 m**. Discovery improves coverage in all eight measured pairs.

The [Robotarium aggregate](Results/robotarium/experiments/all_results.csv) records zero collision intervals/boundary violations, but **32,084 barrier-intervention steps** across all 16 runs and **579 swept-guard steps** in obstacle discovery. These changes to nominal inputs are not collisions or necessarily dangerous events. Zero collisions reflect the combined controller and safety implementation, not a guarantee of nominal repulsion. Small QP residuals can cause baseline drift, and circle contact can stall the team.

| Separate continuous validation | Earlier one robot | Final interacting two robots |
| --- | ---: | ---: |
| Initial collective position error (units) | 0.0036055513 | $`1.71464282\times10^{-4}`$ |
| Final error at 20 s (units) | $`1.82394849\times10^{-9}`$ | $`7.65361637\times10^{-11}`$ |
| Initial relative mechanical energy | $`5.82844603\times10^{-6}`$ | $`3.86319723\times10^{-8}`$ |
| Maximum numerical energy-balance residual | $`1.60668890\times10^{-10}`$ | $`1.21043750\times10^{-12}`$ |

Both trajectories remain within their certified neighborhoods at saved samples and recover toward equilibrium. Final energies are at cancellation-roundoff scale; error need not decrease monotonically. The analytical invariant sets, rather than sampling alone, supply the continuous-model guarantee.

## Figures and visual demonstrations

<img src="Results/experiments/comparisons/01_coverage_vs_time.png" width="640" alt="Historical baseline versus discovery coverage over time">

*Matched historical five-robot coverage: discovery continues gaining coverage after baseline deployment levels off. Both curves include time-zero sensing.*

<img src="Results/theoretical_validation_multi_robot/perturbation_recovery.png" width="420" alt="Approved three-panel interacting two-robot perturbation recovery figure">

*The certified two-robot geometry and nonsymmetric local recovery paths. Local axes explicitly display $`10^{-4}`$ units; the data are not enlarged or altered. This approved recovery PNG is 600 DPI.*

Additional figures, with their intended interpretation:

| Evidence | Figure links |
| --- | --- |
| Team size and environment effects; finite tested cases, not general scaling laws | [Robot counts](Results/experiments/comparisons/02_robot_counts.png), [layouts](Results/experiments/comparisons/03_environments.png) |
| Initialization variability and sample summaries | [Individual seeds](Results/experiments/comparisons/04_random_seeds.png), [mean coverage](Results/experiments/comparisons/05_mean_coverage.png) |
| Censored threshold times and the coverage/travel trade-off | [Thresholds](Results/experiments/comparisons/06_threshold_times.png), [approved horizontal travel chart](Results/experiments/comparisons/07_travel_distance.png) |
| Original baseline/discovery geometry and cumulative sensing | [Baseline environment](Results/baseline/environment.png), [discovery environment](Results/discovery/environment.png), [baseline coverage map](Results/baseline/coverage_map.png), [discovery coverage map](Results/discovery/coverage_map.png) |
| Original individual histories and paths | [Baseline coverage](Results/baseline/coverage_vs_time.png), [discovery coverage](Results/discovery/coverage_vs_time.png), [baseline trajectories](Results/baseline/trajectories.png), [discovery trajectories](Results/discovery/trajectories.png) |
| Interacting continuous-model dissipation, speed and recovery error | [Energy](Results/theoretical_validation_multi_robot/energy_vs_time.png), [speed](Results/theoretical_validation_multi_robot/speed_vs_time.png), [error](Results/theoretical_validation_multi_robot/distance_to_equilibrium.png) |
| Earlier single-robot example | [Energy](Results/theoretical_validation/energy_vs_time.png), [speed](Results/theoretical_validation/speed_vs_time.png), [error](Results/theoretical_validation/distance_to_equilibrium.png), [recovery](Results/theoretical_validation/perturbation_recovery.png) |
| [Robotarium figures](Results/robotarium/figures/): independent unicycle-engine comparison and obstacle behavior | [Robotarium coverage](Results/robotarium/figures/coverage_vs_time.png), [primary comparison](Results/robotarium/figures/baseline_vs_discovery.png), [trajectories](Results/robotarium/figures/discovery_trajectories.png), [counts](Results/robotarium/figures/robot_counts.png), [obstacles](Results/robotarium/figures/obstacle_comparison.png), [safety](Results/robotarium/figures/safety_vs_time.png) |

The three approved report revisions—workspace, travel and interacting recovery—are 600-DPI PNGs. Historical plotting modules still generate earlier layouts. Their numerical calculations are unchanged; exact regeneration of the approved presentation needs the separate temporary renderer, whose publication is a pending recommendation. Other theory figures retain their original 300-DPI exports.

## Simulation videos

| Video | Demonstration | Specifications | Size (bytes) |
| --- | --- | --- | ---: |
| [Original baseline](Videos/baseline.mp4) | Historical repulsion-only deployment and coverage plateau | 960×960; 20 fps; 1,201 frames; 60.05 s | 743356 |
| [Original discovery](Videos/discovery.mp4) | Historical private-map exploration around obstacles | 960×960; 20 fps; 1,201 frames; 60.05 s | 1208346 |
| [Robotarium baseline](Videos/robotarium/baseline.mp4) | Open-layout unicycle deployment with safety filtering | 960×640; 10 fps; 301 frames; 30.10 s | 168187 |
| [Robotarium discovery](Videos/robotarium/discovery.mp4) | Open-layout unicycle exploration with safety filtering | 960×640; 10 fps; 301 frames; 30.10 s | 435444 |
| [Interacting perturbation recovery](Videos/theoretical_validation_multi_robot/fixed_field.mp4) | Two robots recover toward the certified equilibrium; workspace and local views | 960×960; 20 fps; 401 frames; 20.05 s | 325336 |

All are H.264/yuv420p MP4s. Stream metadata and full FFmpeg decoding were checked during this documentation update; this is not a claim that every browser player was tested. The original pair uses the saved seed-598, gain-0.35 historical configuration, original circles and identical starts. It shows the full 60 s at approximately real time, including both endpoints, with thin semi-transparent trails, robot markers, obstacles, explored regions and timestamps. Initial coverage is about 13.57% because sensing occurs at time zero.

Robotarium videos replay all 99 simulated seconds at approximately 3.3× playback through the native engine; the theory video represents 20 s including endpoints. They do not claim physical hardware execution. Encoded bytes can vary between FFmpeg/font environments even when numerical histories and specifications match.

## Repository structure

The public repository and the documentation additions are organized as follows. Internal research notes, source-paper PDFs, development archives, environment backups and caches remain local.

```text
MAE598-Multi-Robot-Exploration/
├── README.md
├── .gitignore
├── requirements.txt
├── requirements-robotarium.txt
├── Code/
│   ├── config.py                 # configuration and validation
│   ├── controllers.py            # baseline and private-map discovery forces
│   ├── environment.py            # grid, samples, sensing and contact geometry
│   ├── robots.py                 # initialization and capped motion
│   ├── simulation.py             # original simulation loop and private maps
│   ├── main.py                   # original simulator CLI
│   ├── experiments.py            # paired experiments and historical verification
│   ├── comparison.py             # saved-data comparisons
│   ├── visualization.py          # exports and GIF animation
│   ├── validation.py             # independent geometric/coverage checks
│   ├── theoretical_analysis.py   # earlier one-robot continuous verification
│   ├── multi_robot_theoretical_analysis.py
│   ├── render_videos.py           # historical replay and separate MP4 rendering
│   ├── workspace_model.py         # original workspace figure factory
│   ├── robotarium_validation.py
│   ├── robotarium_analysis.py
│   ├── test_baseline.py
│   ├── test_discovery.py
│   ├── test_experiments.py
│   ├── test_theory.py
│   ├── test_multi_robot_theory.py
│   └── test_robotarium.py
├── docs/                          # six technical documents listed below
├── Results/
│   ├── workspace_model.png
│   ├── baseline/
│   ├── discovery/
│   ├── experiments/               # canonical numerical records and comparisons
│   ├── theoretical_validation/    # earlier single-robot evidence
│   ├── theoretical_validation_multi_robot/
│   │   ├── mathematical_derivation.md
│   │   ├── equilibrium_certificate.json
│   │   ├── fixed_field_history.csv
│   │   └── ...                    # parameters, checks, figures and historical hashes
│   └── robotarium/                # public aggregate and selected figures
└── Videos/
    ├── baseline.mp4
    ├── discovery.mp4
    ├── robotarium/
    │   ├── baseline.mp4
    │   └── discovery.mp4
    └── theoretical_validation_multi_robot/
        └── fixed_field.mp4
```

Certificates are mathematical/numerical evidence, not configuration defaults. Public Robotarium artifacts are intentionally compact: complete raw historical states, commands, maps and auxiliary records are in a local backup, not an implicitly available clone dependency. The final report was supplied separately; no unavailable report or LaTeX source is linked as a repository file.

## Installation and environment setup

Use **Python 3.11**; the tested environment is 3.11.7. The original simulator was previously used with Python 3.9, while the optional Robotarium work was validated in Python 3.11. Run commands from the repository root:

```sh
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

On Windows, activate with `.venv\Scripts\activate` instead. Runtime pins are NumPy 2.0.2, SciPy 1.13.1, Matplotlib 3.9.4, Pandas 2.3.3 and Pillow 11.3.0. Pillow supports GIF export without FFmpeg. SciPy is used by the separate continuous theoretical validation.

Optional Robotarium installation:

```sh
python -m pip install --only-binary=cvxopt -r requirements-robotarium.txt
```

This pins CVXOPT 1.3.2 and the official Robotarium revision identified above. Git is needed for the upstream package. A compatible CVXOPT wheel was used on the tested Apple Silicon/Python 3.11 system; that does not guarantee a wheel for every OS/Python combination. No SuiteSparse compilation was needed in that tested setup.

For MP4 rendering/verification, install FFmpeg with FFprobe and a `libx264` encoder on `PATH`:

```sh
ffmpeg -version
ffprobe -version
ffmpeg -hide_banner -encoders
```

These are system tools rather than Python dependencies. Restricted cache environments can use `MPLCONFIGDIR=/tmp/mae_matplotlib XDG_CACHE_HOME=/tmp/mae_cache` on Unix-like systems.

An earlier Anaconda-based project environment had an incompatible `readline` extension that crashed pip or pytest. The completed fresh-environment audit did not need this workaround; it remains available if that environment issue occurs. The process-local workaround disables that optional interactive import without changing simulation code or replacing system libraries:

```sh
python - <<'PY'
import runpy, sys
sys.modules['readline'] = None
sys.argv = ['pip', 'install', '--only-binary=cvxopt', '-r', 'requirements-robotarium.txt']
runpy.run_module('pip', run_name='__main__')
PY
```

Unittest is built into Python. To use the optional pytest runner, install it separately with `python -m pip install pytest`; it is not a runtime requirement.

## Running and reproducing the project

Choose a new or empty destination for every generated run. The commands below avoid protected historical destinations. The completed fresh-clone audit of commit `3b7f24abca42f9c08c15a215022f3d00950db853` executed the historical full suite, both theoretical workflows, all Robotarium comparisons and media generation. Current-default CLI smoke runs were also executed; the full current-default commands below are usage examples rather than a claim that those different configurations were retested. This later correction changes documentation only; it does not claim a future documentation commit was already tested.

**Original simulator, current defaults:**

```sh
python Code/main.py --controller baseline --seed 600 --output Results/baseline_repeat
python Code/main.py --controller discovery --seed 600 --output Results/discovery_repeat
python Code/main.py --controller discovery --seed 600 --duration 5 --output Results/discovery_check --no-animation
```

Available options include `--duration`, `--dt`, `--seed`, `--robots`, `--discovery-gain`, `--discovery-radius` and `--no-animation`. Omitting `--output` chooses historical baseline/discovery folders and is unsuitable for a fresh run. New runs export configurations, trajectories, coverage histories/maps, summaries and PNGs, plus controller GIFs unless disabled. Discovery adds targets, private maps, safety records and validation JSON.

**Comparative experiments and plots, current defaults:**

```sh
python Code/experiments.py --short --output Results/experiments_check
python Code/experiments.py --output Results/experiments_repeat
python Code/comparison.py Results/experiments_repeat
```

The smoke pair is 5 s. The full suite writes results/statistics tables, canonical per-run outputs and seven comparison figures. Fresh suites use gain 0.50 and the current circles; they do not reproduce historical report statistics automatically. Comparison plotting can overwrite figures inside its selected suite, so use the fresh folder above.

**Historical report configurations:**

```sh
python Code/experiments.py --verify --output Results/experiments --verification-output /tmp/mae598_historical_replay_new.json
python Code/render_videos.py --output Videos/historical_repeat
```

The first command restores historical parameters and checks the complete suite against its saved evidence, writing only a separate verification report. The second restores the primary pair, verifies saved trajectories/coverage and renders separate checked MP4s. It refuses existing video destinations without explicit `--overwrite` and refuses outputs under `Results/`; the overwrite flag is not needed for reproduction. An [in-memory primary-pair replay](docs/Simulation_Methodology.md#5-stored-evidence-and-safe-reproduction) is available without video export. There is no historical-configuration switch for a fresh experiment suite; current defaults must not be relabeled as the saved configuration.

**Separate continuous theoretical validation:**

```sh
python Code/theoretical_analysis.py --output Results/theoretical_validation_repeat
python Code/multi_robot_theoretical_analysis.py --output Results/theoretical_validation_multi_robot_repeat --video-output Videos/theoretical_validation_multi_robot_repeat
```

The single-robot command exports its history, parameters, certificate, checks and four figures. The interacting command adds its 20-second recovery video and stream/decode validation. Both preserve the original evidence when fresh destinations are used. The workspace figure entry point writes its published filename; do not run it to regenerate the approved revision without a separate approved rendering workflow.

**Optional Robotarium runs and replay:**

```sh
python Code/robotarium_validation.py --short --output /tmp/mae598_robotarium_smoke_new
python Code/robotarium_validation.py --output Results/robotarium_repeat/experiments
python Code/robotarium_analysis.py --root Results/robotarium_repeat --trials --figures --videos Videos/robotarium_repeat
python Code/robotarium_validation.py --verify Results/robotarium_repeat/experiments/open_n5_seed598 --verification-output /tmp/mae598_robotarium_replay_new.json
```

Robotarium's smoke pair is 3.3 s. Generate the full suite and auxiliary trials before its analysis command reads those files. Verification requires raw baseline/discovery records from the new run or local archive; the public aggregate alone is insufficient for pose/input replay. Existing run/video destinations are protected. See [detailed platform instructions](docs/Robotarium_Validation.md#7-reproduction-and-videos).

## Testing and verification

```sh
python -m unittest discover -s Code -p 'test_*.py' -v
python -m pytest Code/ -q
```

Fresh-installation and reproduction testing of approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` used separate new Python 3.11.7 environments on an existing macOS ARM64 installation. Both dependency installations and `pip check` passed. The core-only suite passed **54 tests**, with **14 optional Robotarium skips**. With Robotarium installed, the complete suite passed **68 tests, zero failures, zero skips and 14 third-party warnings**. All 18 historical Python runs, both mathematical workflows and all 16 Robotarium runs reproduced; both mathematical certificates matched exactly. All compared Robotarium aggregate numerical fields matched, and fresh primary-pair replay had zero maximum pose error. All 40 generated PNGs decoded and all five regenerated MP4s passed full decoding. No project fixes were needed, and all 524 snapshotted original files remained unchanged.

The [saved test log](Results/theoretical_validation_multi_robot/test_results.txt) remains an unchanged historical record. The [verification document](docs/Research_and_Implementation_Verification.md#4-tests-and-recorded-execution) records the newer audit and its limits: this was a fresh-environment test, not a fresh OS, and other operating systems/Python versions were not tested. Exact manually improved figure layouts and nonpublic historical Robotarium raw-state replay remain separate limitations.

For the Anaconda issue, use the process-local test workaround:

```sh
PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/mae598_robotarium_mpl python - <<'PY'
import sys, pytest
sys.modules['readline'] = None
raise SystemExit(pytest.main(['Code/', '-q', '-p', 'no:cacheprovider']))
PY
```

Tests cover force/energy gradients, collective Hessians, exact interval bounds, equilibrium certification, dissipation algebra, recovery, cap independence of the continuous ODE, private sensing, target selection, paired inputs, swept collisions, Robotarium mappings and the two initialization/metadata regressions.

Required historical regression fixtures are `Results/experiments/preservation.json` plus `parameters.json`, `coverage.csv` and `robot_positions.csv` under each of `Results/baseline/` and `Results/discovery/`. Historical verification restores older configuration aliases and resolves older output references against the canonical hierarchy. The manifests retain the hashes of their original executions. Later authorized comments, README edits and figures change some bytes; those historical hashes were not rewritten to conceal version differences. See [verification and provenance](docs/Research_and_Implementation_Verification.md).

The [final-report equation traceability table](docs/Research_and_Implementation_Verification.md#9-final-report-equation-traceability) maps equations (1)–(36) to the detailed derivations, sources and implementation checks.

## Technical documentation

| Document | Purpose |
| --- | --- |
| [Mathematical model development](docs/Mathematical_Model_Development.md) | Literature influences, preliminary-to-final decisions, implemented equations and discovery specialization. |
| [General theoretical analysis](docs/General_Theoretical_Analysis.md) | Complete $`N`$-robot energy, invariant-set and local-stability proofs with assumptions and analytical sources. |
| [Single-robot equilibrium verification](docs/Single_Robot_Equilibrium_Verification.md) | Earlier symmetric example, Hessian and neighborhood calculations, saved evidence and flat-field counterexample. |
| [Simulation methodology](docs/Simulation_Methodology.md) | Configurations, initialization, sensing, safeguards, experiment matrix, metrics and safe historical replay. |
| [Robotarium validation](docs/Robotarium_Validation.md) | Kinematic interface, scale/body changes, filtering, measured comparisons, raw-evidence availability and platform references. |
| [Research and implementation verification](docs/Research_and_Implementation_Verification.md) | Equation-to-code mapping, mathematical checks, test records, provenance and public/archive boundaries. |
| [Canonical two-robot derivation](Results/theoretical_validation_multi_robot/mathematical_derivation.md) | Exact rational bracket, full coupled Hessian, Lipschitz and invariant-neighborhood calculations, and numerical recovery. |

## Limitations and future work

Ideal pose information, noise-free unoccluded sensing and known bounds simplify the warehouse scenario. Occupancy lookahead exceeds exploration sensing. Private maps can lead to repeated team coverage, target switching, oscillation, stagnation or missed cells. Targets are not planned collision-free routes.

Hard finite-range cutoffs are nonsmooth. Finite regularization does not prove collision avoidance. The original global safeguard can stop unrelated robots or deadlock; Robotarium adds centralized QP filtering, wider starts, different body geometry, contact stalls and small solver drift. Continuous theoretical statements do not automatically apply to these hybrid implementations.

The local certificates do not establish arbitrary-team or global convergence, full discovery coverage or hardware safety. The seed sample is small, count/layout cases use one seed each and energy consumption was not measured. There were no physical hardware experiments.

Future work could examine occlusion and localization noise, sensing/gain sensitivity, map exchange, target commitment, broader maps/seeds, distributed safety and hardware validation. None is presented as an implemented result.

## Research references, attribution and AI disclosure

The controller combines research-inspired ideas with project-specific regularization, private-map target selection and derived certificates. External libraries retain their respective authorship and licenses. The software links in the table below are additional authoritative resources, separate from the report's numbered bibliography.

| External software | Actual use and dependency relationship |
| --- | --- |
| [Robotarium Python Simulator](https://github.com/robotarium/robotarium_python_simulator) | Optional directly imported engine, single-integrator/unicycle mapping and barrier utilities; pinned version/revision specified above. |
| [NumPy](https://numpy.org/) | Direct runtime dependency for arrays, seeded generators, vector operations and linear algebra. |
| [SciPy](https://scipy.org/) | Direct runtime dependency: `solve_ivp`/DOP853, `quad` and `cumulative_trapezoid` for separate theoretical validation. |
| [Matplotlib](https://matplotlib.org/) | Direct runtime dependency for figures, `FuncAnimation`, `PillowWriter` and `FFMpegWriter`. |
| [Pandas](https://pandas.pydata.org/) | Direct runtime dependency for CSVs, data frames and grouped experimental summaries. |
| [Pillow](https://python-pillow.org/) | Declared runtime dependency used indirectly through Matplotlib's GIF writer. |
| [FFmpeg and FFprobe](https://ffmpeg.org/) | Separately installed command-line tools for MP4 encoding, stream inspection and full decoding. |
| [CVXOPT](https://cvxopt.org/) | Optional declared package; project code sets solver options while Robotarium makes QP solver calls. |
| [Python Standard Library](https://docs.python.org/3/library/) | Included modules for rational arithmetic, integer square roots, files, JSON, hashes, subprocesses, argument parsing and unittest. |

Final-report references (same numbering as the report):

1. <a id="ref-1"></a> A. Howard, M. J. Matarić and G. S. Sukhatme, “Mobile Sensor Network Deployment using Potential Fields: A Distributed, Scalable Solution to the Area Coverage Problem,” *Distributed Autonomous Robotic Systems 5*, 299–308, 2002. [DOI](https://doi.org/10.1007/978-4-431-65941-9_30).
2. <a id="ref-2"></a> M. Schwager, D. Rus and J.-J. Slotine, “Unifying geometric, probabilistic, and potential field approaches to multi-robot deployment,” *The International Journal of Robotics Research* 30(3), 371–383, 2011. [DOI](https://doi.org/10.1177/0278364910383444).
3. <a id="ref-3"></a> T.-M. Liu and D. M. Lyons, “Leveraging area bounds information for autonomous decentralized multi-robot exploration,” *Robotics and Autonomous Systems* 74, Part A, 66–78, 2015. [DOI](https://doi.org/10.1016/j.robot.2015.07.002).
4. <a id="ref-4"></a> S. Brorson, *Numerically Solving Ordinary Differential Equations*, [Section 7.2: Symplectic Euler](https://math.libretexts.org/Bookshelves/Differential_Equations/Numerically_Solving_Ordinary_Differential_Equations_%28Brorson%29/07%3A_Symplectic_integrators/7.02%3A_Symplectic_Euler).
5. <a id="ref-5"></a> R. Tedrake, *Underactuated Robotics*, [Lyapunov Analysis](https://underactuated.csail.mit.edu/lyapunov.html).
6. <a id="ref-6"></a> J. P. LaSalle, “Some Extensions of Liapunov's Second Method,” *IRE Transactions on Circuit Theory* 7(4), 520–527, 1960. [DOI](https://doi.org/10.1109/TCT.1960.1086720).
7. <a id="ref-7"></a> S. Boyd and L. Vandenberghe, *Convex Optimization*, Cambridge University Press, 2004. [Author-hosted book](https://stanford.edu/~boyd/cvxbook/).
8. <a id="ref-8"></a> S. M. Rump, “Verification methods: Rigorous results using floating-point arithmetic,” *Acta Numerica* 19, 287–449, 2010. [DOI](https://doi.org/10.1017/S096249291000005X).
9. <a id="ref-9"></a> N. J. Higham, [Eigenvalue Inequalities for Hermitian Matrices](https://nhigham.com/2021/03/09/eigenvalue-inequalities-for-hermitian-matrices/), March 9, 2021.
10. <a id="ref-10"></a> SciPy Developers, [DOP853 reference](https://docs.scipy.org/doc/scipy-1.13.1/reference/generated/scipy.integrate.DOP853.html), corresponding to the pinned SciPy release.
11. <a id="ref-11"></a> S. Wilson et al., “The Robotarium: Globally Impactful Opportunities, Challenges, and Lessons Learned in Remote-Access, Distributed Control of Multirobot Systems,” *IEEE Control Systems Magazine* 40(1), 26–44, 2020. [DOI](https://doi.org/10.1109/MCS.2019.2949973); [official project](https://www.robotarium.gatech.edu/).
12. <a id="ref-12"></a> Robotarium, *Robotarium Python Simulator*, version 2.1.0, [official source](https://github.com/robotarium/robotarium_python_simulator); [pinned revision](https://github.com/robotarium/robotarium_python_simulator/tree/2b1b6136a242c164e53081b794ebf10d904cbaae).
13. <a id="ref-13"></a> A. D. Ames, X. Xu, J. W. Grizzle and P. Tabuada, “Control Barrier Function Based Quadratic Programs for Safety Critical Systems,” *IEEE Transactions on Automatic Control* 62(8), 3861–3876, 2017. [DOI](https://doi.org/10.1109/TAC.2016.2638961).
14. <a id="ref-14"></a> L. Wang, A. D. Ames and M. Egerstedt, “Safety Barrier Certificates for Collisions-Free Multirobot Systems,” *IEEE Transactions on Robotics* 33(3), 661–674, 2017. [DOI](https://doi.org/10.1109/TRO.2017.2659727).
15. <a id="ref-15"></a> OpenAI, *ChatGPT*, 2026, generative AI tool. [Official website](https://chatgpt.com/).
16. <a id="ref-16"></a> OpenAI, *Codex*, 2026, AI coding tool. [Official documentation](https://developers.openai.com/learn/codex).

Publisher/author links establish attribution; access to metadata does not imply unrestricted full-text access or redistribution permission. Local source-paper PDFs are not computational inputs and are not included as public attachments. The [technical documents](#technical-documentation) distinguish the source techniques from the project's calculations, and existing source attribution comments remain intact.

**AI assistance disclosure:** ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](#ref-15) and [Codex [16]](#ref-16). Generated material was reviewed, modified and tested, and mathematical derivations, numerical results and citations were checked, as disclosed in the final course report. This statement includes repository and reproduction work completed after the report's earlier disclosure. It records actual assistance; disclosure alone does not establish course permission for every type of use.
