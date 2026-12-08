# Robotarium Validation

This validation tests whether the project's exploration decisions remain useful with an independent unicycle simulation engine, platform command limits and explicit safety filtering. All experiments are local Robotarium simulations, not physical or remote-testbed robot trials. They complement, rather than replace, the original second-order Python simulator and the continuous theoretical examples.

## 1. Software and external functions

The optional [dependency file](../requirements-robotarium.txt) pins Robotarium Python Simulator **2.1.0** at commit `2b1b6136a242c164e53081b794ebf10d904cbaae` and CVXOPT 1.3.2. The tested environment used Python 3.11.7, NumPy 2.0.2, SciPy 1.13.1, Matplotlib 3.9.4, Pandas 2.3.3 and Pillow 11.3.0.

[The adapter](../Code/robotarium_validation.py) imports the official `Robotarium`, `create_si_to_uni_mapping` and `create_si_barrier_certificate_with_boundary`. It reuses the project's baseline forces, target selection, discovery attraction, private-map updates and vector limiter. It configures CVXOPT solver options; the external Robotarium utility performs the QP solve. The [analysis module](../Code/robotarium_analysis.py) supplies auxiliary trials, figures and native-engine video replay.

The upstream software is called as a dependency rather than vendored into the project. Its license and authorship remain with its contributors. [The pinned source](https://github.com/robotarium/robotarium_python_simulator/tree/2b1b6136a242c164e53081b794ebf10d904cbaae) identifies the implementation; upgrades require renewed validation, particularly because diagnostics and video rendering use some internal attributes.

## 2. Coordinates, geometry and information

Map a project position $`x`$ to metres by

```math
p=0.09(x-[10,10]^T).
```

The 20 × 20 workspace becomes $`[-0.9,0.9]^2`$, inside the native 3.2 × 2.0 m arena. Grid, obstacle, sensing and interaction lengths use this scale.

| Quantity | Platform setting |
| --- | --- |
| Grid side | 0.0225 m |
| Exploration / occupancy radius | 0.225 / 0.45 m |
| Robot / obstacle interaction radius | 0.36 / 0.18 m |
| Maximum boundary sample spacing | 0.045 m |
| Body radius | 0.095 m |
| Forward projection / projected pair safety radius | 0.03 / 0.25 m |
| Planar reference cap | 0.08 m/s |
| Wheel linear-speed cap / wheelbase | 0.2 m/s / 0.11 m |
| Swept body margin | $`10^{-6}`$ m |
| Virtual mass / damping | 1 / 1.5 |
| Robot / obstacle gain; discovery gain | 2 / 0.35; 1.2 |
| Horizon / native timestep | 99 / 0.033 s |

Uniformly scaling the original 0.2-unit radius would give only 0.018 m, understating the native collision envelope. The adapter explicitly enlarges the body radius to 0.095 m and enforces at least 0.27 m initial center spacing using the existing sampler with an enlarged placement radius. Shared seeded headings preserve initial projected-point spacing. Both controllers in a pair receive the same full poses.

In the five-robot seed-598 case, the larger spacing causes two robots to use the sampler's wider fallback. One initially has zero repulsive force. Baseline mainly makes a short deployment adjustment; discovery continues pursuing its exploration objective. This context matters when interpreting the large travel difference.

Open cases contain no circles. The obstacle case scales the historical circles (9,7,1.5), (11,13,2), (15,6,1.3). Coverage and maps use actual axle positions, ideal localization and unoccluded sensing. Private maps are not shared. Native noisy sensor channels are unused; their RNG state is managed so it does not alter the caller's random state.

## 3. Reference dynamics and unicycle mapping

The nominal forces update a damped, capped virtual planar reference velocity. After scaling to metres per second and limiting its magnitude, the reference is filtered through the official barrier utility.

Robotarium advances axle pose $`p_i,\theta_i`$ with

```math
\dot p_i=v_{u,i}\begin{bmatrix}\cos\theta_i\\\sin\theta_i\end{bmatrix},
\qquad \dot\theta_i=\omega_i.
```

The official mapping controls a point a distance $`d=0.03`$ m ahead of the axle:

```math
q_i=p_i+d\begin{bmatrix}\cos\theta_i\\\sin\theta_i\end{bmatrix},
\quad
v_{u,i}=[\cos\theta_i,\sin\theta_i]u_i,
\quad
\omega_i=\frac1d[-\sin\theta_i,\cos\theta_i]u_i.
```

These relations give $`\dot q_i=u_i`$ in continuous unicycle kinematics, not $`\dot p_i=u_i`$. The native Euler step does not give exact discrete second-order equivalence.

Wheel-speed scaling and a common swept-motion fraction can further reduce both commands. The filtered reference is fed back into the virtual velocity state to avoid accumulating an unrealizable velocity. Damping therefore acts on an internal reference, not measured physical momentum. Main exploration forces are evaluated at axle positions; the separate fixed-field trial uses projected positions.

## 4. Safety mechanisms and their interpretation

The centralized barrier QP filters projected-point pair separation and square boundaries, with safety radius 0.25 m and gain 100. A projected separation of 0.25 m with two 0.03 m offsets gives an axle-separation lower bound of 0.19 m in the corresponding continuous geometric argument. The projected wall inset similarly accounts for the body and projection. These calculations explain design choices; they are not an unconditional theorem for the discretized, filtered implementation.

The official pair/boundary barrier does not enforce circular-obstacle clearance. The project's additional swept-disk guard checks predicted axle motion, scales wheel commands by a common factor and uses a one-micrometre margin to avoid floating-point penetration at contact. Independent swept checks evaluate actual saved pair and circle motion and body-wall clearances. Native diagnostics also check the realized run.

A logged barrier-intervention step means a planar reference component changed by more than $`10^{-7}`$ m/s. It does not mean a collision occurred, that a QP constraint was active or that the robot was in immediate danger. Small solver residuals can produce baseline drift. Wheel-limit and swept-guard events are separate quantities.

The team guard is centralized and can pause unrelated robots. The main experiments do not validate physical staging, sensor uncertainty, hardware tracking or continuous-time safety between native Euler intervals. Direct-start mode skips upstream drive-on initialization.

## 5. Comparative experiment matrix and results

The [public aggregate CSV](../Results/robotarium/experiments/all_results.csv) contains eight matched pairs, or 16 main runs:

- Open layout, seed 598, with 3, 5 and 8 robots.
- Five-robot open layout with four additional seeds: 42, 123, 2026 and 7.
- Five-robot historical-circle layout, seed 598.

The five-robot open seed-598 case is counted once, not once per category. Every run spans 99 s, 3,000 steps and 3,001 states. Travel is total actual axle distance in metres. Coverage includes time-zero sensing; threshold and sampled-coverage interpretations are consistent with the original simulator.

| Layout | Robots | Seed | Baseline coverage (%) | Discovery coverage (%) |
| --- | ---: | ---: | ---: | ---: |
| Open | 3 | 598 | 14.4375 | 73.5625 |
| Open | 5 | 598 | 23.5781 | 99.2031 |
| Open | 8 | 598 | 37.8594 | 99.8281 |
| Open | 5 | 42 | 23.8750 | 99.7188 |
| Open | 5 | 123 | 24.2656 | 98.4219 |
| Open | 5 | 2026 | 23.6719 | 98.6250 |
| Open | 5 | 7 | 24.0938 | 98.7812 |
| Obstacles | 5 | 598 | 25.1335 | 98.0140 |

For the five-robot open seed-598 pair, both start at 21.953125% coverage. Team travel is 0.1858087366 m for baseline and 19.4663230 m for discovery (see the CSV for full precision). Across the five five-robot open seeds, coverage is 23.896875 ± 0.286112% versus 98.950000 ± 0.516736%, and mean travel is 0.143519 versus 19.276946 m. SD uses $`n-1`$; coverage SD is in percentage points.

All 16 aggregate records show zero robot/obstacle collision intervals and no boundary violation. Barrier changes occur in all 16 runs, totaling **32,084 steps**; obstacle discovery invokes the swept guard on **579 steps**. Zero recorded collisions are a result of the combined nominal controllers and safety layers, not a guarantee supplied by nominal repulsion alone. The minimum recorded swept pair separation over these runs is about 0.236579 m. The smallest reported circle clearance is a numerical margin, not a hardware tolerance.

Discovery improves coverage in all eight measured pairs with substantially greater travel. Three-robot coverage remains 73.5625%; there is no universal high-coverage or efficiency guarantee. These outcomes are not interchangeable with the original historical 24.1322% / 99.3158% results because horizon, timestep, body size, starts and dynamics differ.

Available figures: [coverage histories](../Results/robotarium/figures/coverage_vs_time.png), [primary comparison](../Results/robotarium/figures/baseline_vs_discovery.png), [discovery trajectories](../Results/robotarium/figures/discovery_trajectories.png), [team sizes](../Results/robotarium/figures/robot_counts.png), [obstacle comparison](../Results/robotarium/figures/obstacle_comparison.png), [safety histories](../Results/robotarium/figures/safety_vs_time.png).

## 6. Auxiliary trials and archive availability

The original study also ran deliberate near-wall/near-neighbor stress starts and a one-robot projected-point fixed-field trial. The stress starts were physically collision-free but outside the conservative barrier admissibility targets; they test recovery rather than forward invariance from an admissible state.

The fixed-field trial uses the earlier 3 × 3 equilibrium, scale 0.5 m/unit, 0.1 m body radius, 19.8 s and 600 native steps. Projected error falls from 0.0036055513 to $`9.6091792113\times10^{-10}`$ project units. Its energy-like diagnostic is potential at the projected position plus the kinetic expression of the internal reference, not physical unicycle mechanical energy. The native step and feedback prevent transferring the continuous energy proof.

Detailed historical states, inputs, maps, installation/provenance records, five-seed summaries, auxiliary trials and verification JSONs are retained in a local Robotarium backup. That backup was inspected during documentation preparation; its numerical aggregate matches the public CSV after excluding path metadata, and its fixed-field summary supports the value above. It is not part of a fresh clone, so no public links to absent raw files are supplied here.

The aggregate CSV permits recomputation of reported coverage statistics and intervention totals. Independent geometric revalidation and exact historical input replay require the archived raw records or a fresh run. Selective publication of those records requires separate approval; the entire backup is not an automatic public dependency.

## 7. Reproduction and videos

Use Python 3.11 and install the optional pinned dependencies and FFmpeg/FFprobe with `libx264` available:

```sh
python -m pip install --only-binary=cvxopt -r requirements-robotarium.txt
python Code/robotarium_validation.py --short --output /tmp/mae598_robotarium_smoke_new
python Code/robotarium_validation.py --output Results/robotarium_repeat/experiments
python Code/robotarium_analysis.py --root Results/robotarium_repeat --trials --figures --videos Videos/robotarium_repeat
python Code/robotarium_validation.py --verify Results/robotarium_repeat/experiments/open_n5_seed598 --verification-output /tmp/mae598_robotarium_replay_new.json
```

The short pair is 3.3 s and is not the full comparison. Generate the full suite and auxiliary trials before the analysis command reads those outputs. The figure operation reads saved states; videos replay saved inputs through the native engine. Verification recomputes controller decisions and compares poses/inputs within $`10^{-10}`$, coverage exactly and maps/targets exactly, allowing matching target NaNs. Existing destinations are protected as specified by each entry point. Use new paths; do not restore or overwrite the historical folders merely to run these commands.

The completed fresh-environment audit of commit `3b7f24abca42f9c08c15a215022f3d00950db853` executed all 16 main runs and auxiliary trials, generated figures/videos and replayed the fresh primary pair. Every compared aggregate numerical field matched the public historical CSV; fresh pose/input replay passed with zero maximum pose error. This was fresh simulation reproduction, not replay of nonpublic historical raw states. [The README](../README.md#installation-and-environment-setup) records the tested Anaconda `readline` workaround and dependency setup.

Published [baseline](../Videos/robotarium/baseline.mp4) and [discovery](../Videos/robotarium/discovery.mp4) MP4s replay the five-robot open pair: H.264/yuv420p, 960 × 640, 10 fps, 301 frames and 30.10 s, representing all 99 simulated seconds at approximately 3.3× playback. These are distinct from the original 960 × 960 historical videos. File specifications and full decoding were checked during documentation preparation; this does not assert browser playback or hardware execution. Encoded bytes can vary with FFmpeg and fonts.

## 8. References, limitations and disclosure

- S. Wilson et al., “The Robotarium: Globally Impactful Opportunities, Challenges, and Lessons Learned in Remote-Access, Distributed Control of Multirobot Systems,” *IEEE Control Systems Magazine* 40(1), 26–44, 2020, [DOI](https://doi.org/10.1109/MCS.2019.2949973).
- Robotarium contributors, [Robotarium Python Simulator](https://github.com/robotarium/robotarium_python_simulator), version and revision specified above; [official project](https://www.robotarium.gatech.edu/).
- A. D. Ames, X. Xu, J. W. Grizzle and P. Tabuada, “Control Barrier Function Based Quadratic Programs for Safety Critical Systems,” *IEEE Transactions on Automatic Control* 62(8), 3861–3876, 2017, [DOI](https://doi.org/10.1109/TAC.2016.2638961).
- L. Wang, A. D. Ames and M. Egerstedt, “Safety Barrier Certificates for Collisions-Free Multirobot Systems,” *IEEE Transactions on Robotics* 33(3), 661–674, 2017, [DOI](https://doi.org/10.1109/TRO.2017.2659727).

These sources identify external software and barrier methods; they do not prove the full adapted switching system. Further limitations include ideal sensing/localization, no occlusion, a small seed sample, contact stalls, numerical QP drift and no physical experiments. See [general proof scope](General_Theoretical_Analysis.md#5-why-this-does-not-prove-discovery-convergence).

ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16). The final report records the earlier assistance, review and testing; this disclosure also includes subsequent repository and reproducibility work. This description does not infer course authorization merely from disclosure.
