# Research and Implementation Verification

This document connects the finalized model, proofs and reported outcomes to inspectable source and saved evidence. It separates completed verification records from checks performed during the documentation update. It does not certify unexamined requirements, authorize AI use.

## 1. Evidence and adaptation map

| Claim or method | Source implementation | Evidence and scope |
| --- | --- | --- |
| Local finite-range regularized repulsion | [controllers.py](../Code/controllers.py), `repulsion`, `baseline_forces` | Outward vectors, self-exclusion, cubic denominator and finite cutoffs; research-inspired adaptation. |
| Private-map discovery | [controllers.py](../Code/controllers.py), `discovery_target`, `discovery_force`; [simulation.py](../Code/simulation.py), `update_local_maps` | Nearest known-free/private-unexplored cell, row-major tie breaking, constant scaling and normalized attraction. No communication or team-coverage feedback. |
| Damped capped motion | [robots.py](../Code/robots.py), `advance`, `limit_vectors` | Velocity-first update, norm caps and separate global contact stop; not the continuous theorem's ODE. |
| Coverage and swept safety | [environment.py](../Code/environment.py), [validation.py](../Code/validation.py) | Cumulative grid-center coverage and independent pair/circle segment checks. |
| Matched experiments and statistics | [experiments.py](../Code/experiments.py), [comparison.py](../Code/comparison.py) | Common starts, canonical reuse, first sampled thresholds and sample SD. |
| General potential and energy identity | [theoretical_analysis.py](../Code/theoretical_analysis.py), `radial_potential`, `potential_energy`, `potential_hessian` | [General proof](General_Theoretical_Analysis.md), with unordered pair counting and fixed smooth active sets. |
| Earlier one-robot certificate | `theoretical_analysis.equilibrium_case` | [Public exposition](Single_Robot_Equilibrium_Verification.md), [certificate](../Results/theoretical_validation/equilibrium_certificate.json), [history](../Results/theoretical_validation/fixed_field_history.csv). |
| Final interacting certificate | [multi_robot_theoretical_analysis.py](../Code/multi_robot_theoretical_analysis.py), `Interval`, `symmetric_bounds`, `collective_hessian`, `equilibrium_case` | [Canonical derivation](../Results/theoretical_validation_multi_robot/mathematical_derivation.md), [certificate](../Results/theoretical_validation_multi_robot/equilibrium_certificate.json), [numerical checks](../Results/theoretical_validation_multi_robot/summary.json). |
| Robotarium adapter and filtering | [robotarium_validation.py](../Code/robotarium_validation.py), [robotarium_analysis.py](../Code/robotarium_analysis.py) | [Methodology and source attribution](Robotarium_Validation.md); imported official engine, mapping and barrier functions. |

The [model-development account](Mathematical_Model_Development.md) preserves the distinction between preliminary research options and the finalized controller. Optional explored-cell repulsion, communication, vortex/noise fields, global coverage scaling, deliberately dispersed starts and rooms/doorways were not implemented as part of the reported experiment matrix.

## 2. Mathematical checks

The general dissipation and local-stability arguments are analytical statements with explicit hypotheses. The earlier single-robot construction and final two-robot construction establish those hypotheses for their particular neighborhoods. Three-, five- and eight-robot coverage experiments are empirical comparisons, not certificates for arbitrary team equilibria.

The two-robot certificate uses exact rational intervals, sign-certified bisection and integer-square-root enclosures. Exported interval endpoints are rounded outward. Its four collective eigenvalue formulas include the off-diagonal pair blocks and the negative tangential pair curvature. The pair Hessian Lipschitz estimate includes the difference-map factor $`2\sqrt2`$; a per-robot block test alone would not certify the collective Hessian.

Re-evaluation of the saved bracket during documentation review gives endpoint forces of opposite sign, the recorded positive eigenvalue intervals and a collective Lipschitz enclosure of approximately [275.3856300815619, 275.3856300815620]. Thus 276 is conservative. The resulting $`0.574I\preceq H\preceq4.641I`$ bound on the radius-0.001 ball supports $`c=1.435\times10^{-7}\lt 2.87\times10^{-7}`$. The saved initial energy upper bound is below $`6.873\times10^{-8}\lt c`$.

The saved trajectory's dissipation-rate column agrees with $`-1.5\sum_i\lVert v_i\rVert^2`$. This check, the small numerical balance residual and recovery error support consistency; the ODE integration is not an interval-enclosed trajectory proof. Tiny negative relative energies and positive increments at roundoff scale are retained rather than hidden.

## 3. Experimental consistency

The [original table](../Results/experiments/all_results.csv) contains 22 category rows using 18 distinct simulations. The [Robotarium table](../Results/robotarium/experiments/all_results.csv) contains 16 main simulations. Recomputing their statistics supports the final report's tables and main coverage values.

One rounding correction is used throughout this documentation: the original five-seed mean paired improvement is **70.42 percentage points**, calculated from unrounded data. Subtracting displayed means instead produces 70.43. No saved CSV or report was changed to force agreement.

Robotarium's aggregate table records 32,084 barrier-intervention steps, 579 swept-guard steps and zero reported collision intervals/boundary violations. These are aggregate records, not an independent geometric proof. Raw states and commands are needed for independent swept revalidation; those historical records are archived locally.

## 4. Tests and recorded execution

The six test files are [baseline](../Code/test_baseline.py), [discovery](../Code/test_discovery.py), [experiments](../Code/test_experiments.py), [general/single-robot theory](../Code/test_theory.py), [interacting theory](../Code/test_multi_robot_theory.py) and [Robotarium](../Code/test_robotarium.py).

They cover force directions and finite values, initialization's last-attempt boundary, maps and targets, motion caps, collision checks, path portability, paired starts, historical full-state replay, potential gradients, Hessian derivatives, interval arithmetic, neighborhood bounds, dissipation algebra and recovery. The continuous tests also show that discrete cap settings do not change their ODE integration. The Robotarium tests check APIs, transforms, mapped velocities, bounded inputs, actual-position coverage, safety guard behavior, repeatability and caller RNG preservation.

The recorded complete suite has **68 passing tests**, including 14 optional Robotarium tests. The [saved multi-robot test log](../Results/theoretical_validation_multi_robot/test_results.txt) records 68 passes and 14 third-party Matplotlib/Pyparsing warnings. Earlier 46-, 48- and 62-test statements describe historical milestones. They should not be mistaken for the current suite size. When Robotarium or CVXOPT is absent, its 14-test class skips explicitly rather than making the original simulator depend on optional packages.

Run from the repository root:

```sh
python -m unittest discover -s Code -p 'test_*.py' -v
python -m pytest Code/ -q
```

Pytest is an optional test runner, installed separately; unittest is included with Python. For the documented Anaconda `readline` crash, use the [process-local workaround](../README.md#installation-and-environment-setup). A subsequent completed fresh-installation audit tested approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` in a public clone using separate new Python 3.11.7 environments on macOS ARM64. The core-only suite passed 54 tests with 14 optional skips. The Robotarium-enabled suite passed 68 tests with zero failures, zero skips and 14 third-party warnings. Both installations and pip consistency checks passed, without project fixes or ignored local evidence. This later documentation correction did not rerun those simulations or change the tested commit.

All 18 historical Python simulations reproduced within the public verifier's tolerances (state/coverage/target histories: absolute tolerance $`10^{-12}`$; metrics: $`10^{-10}`$; grids/maps/events: exact). The primary pair had zero maximum position and coverage differences. Both mathematical certificates matched exactly; single- and two-robot histories differed by at most $`4.34\times10^{-19}`$ and $`5.43\times10^{-20}`$, respectively. All 16 fresh Robotarium runs matched every compared aggregate numerical field exactly; fresh primary-pair pose replay had zero maximum error. All 40 generated PNGs decoded, all five regenerated MP4s passed full decoding, and all 524 snapshotted original files remained unchanged.

The one-robot fresh parameter record uses current aliases and unused seed 600 instead of historical seed 598; explicit initial states make this seed irrelevant to that ODE. Two original MP4 encoded sizes differed slightly while histories/specifications agreed. The audit used an existing macOS installation, not a fresh OS; other operating systems/Python versions were not tested. Its detailed command logs are retained locally rather than presented as public files. Existing saved test logs, certificates and manifests retain their historical content.

## 5. Historical fixtures, paths and hashes

The required original regression fixtures are the [preservation manifest](../Results/experiments/preservation.json) and `parameters.json`, `coverage.csv`, `robot_positions.csv` under each of [baseline](../Results/baseline/) and [discovery](../Results/discovery/). Historical replay also reads the canonical experiment data hierarchy, including discovery maps/targets and safety records where applicable.

Older parameter keys are retained in JSON and mapped to current configuration names during replay. Older absolute output references can be resolved against the canonical hierarchy; newly generated experiment metadata uses appropriate repository-relative paths. None of those compatibility rules changes controller equations or stored numerical values.

The [interacting artifact manifest](../Results/theoretical_validation_multi_robot/artifact_manifest.json), [verification record](../Results/theoretical_validation_multi_robot/verification.json) and [reproduction check](../Results/theoretical_validation_multi_robot/reproduction_check.json) describe the files and executions when recorded. The approved later attribution comments, README improvements, editorial documentation and recovery-figure update necessarily change some file bytes. The manifests retain their original hashes instead of implying that later versions produced earlier records.

A byte-hash mismatch is therefore a provenance/version question, not by itself evidence of a numerical regression. The current documentation update preserves executable source, certificates, numerical data, videos and historical manifests. Its new Markdown files do not retrospectively change earlier execution evidence.

The single-robot certificate's local research-note path is likewise a historical provenance field. The public single-robot document explains that proof without changing the certificate or publishing the internal folder.

## 6. Public evidence and local archives

Public evidence includes the original numerical histories, experiment tables, theory CSVs/certificates, selected figures and five MP4s. The [README documentation index](../README.md#technical-documentation) provides navigation. Public Robotarium evidence is a compact aggregate and selected figures/videos; its full historical raw hierarchy is not included.

The local Robotarium backup was found and inspected during documentation preparation. It contains installation/example records, raw controller histories/inputs/maps, five-seed statistics, auxiliary trials and verification records. Its numerical aggregate matches the public CSV apart from path metadata. The archived projected-point summary supports the reported $`9.60918\times10^{-10}`$ final error. A fresh clone cannot read that private backup, so absent files are not presented as working public links.

The original research PDFs, working notes, development command checks, environment backups, machine caches and submission planning stay local. The paper PDFs are research references rather than computational inputs. The final report PDF used for this review was supplied separately; a LaTeX source was not located in the project or relevant available downloaded archives. Public documentation does not claim to have reviewed a source file that was unavailable.

## 7. Figure and video reproducibility

The current approved workspace, travel and interacting-recovery PNGs are 600-DPI report exports made with a separate temporary renderer. The canonical plotting modules still produce the earlier presentation. All underlying geometry, bar values and trajectory samples were checked when the revisions were approved. Adding a standalone renderer is a separate recommended change, not part of this documentation-only update.

The five existing MP4 paths, sizes and streams were inspected and the files were decoded with FFmpeg during this documentation review. No videos were regenerated. Decoding verifies readable encoded streams; it is not a claim that browser playback or every hosting interface was tested. Metadata and byte counts are listed in the [video table](../README.md#simulation-videos).

## 8. Attribution and limits of the review

Complete model references are in [model development](Mathematical_Model_Development.md#references-and-attribution); analytical sources are in [general theory](General_Theoretical_Analysis.md#6-attribution-and-evidence); platform sources are in [Robotarium validation](Robotarium_Validation.md#8-references-limitations-and-disclosure). Publisher metadata, accessible source material and local research copies were distinguished rather than treating a DOI landing page as unrestricted full-text verification.

The proofs establish a conditional continuous-model result and specific local certificates. The comparative data establish outcomes for the measured settings. Neither establishes global coverage, hardware safety, a general discovery stability theorem or measured energy efficiency.

ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16). The final report records review and checks of generated material. Disclosure reports actual assistance and does not itself resolve course-policy permission for every use.

## 9. Final-report equation traceability

This table uses the attached final report's equation numbers and bibliography. A numerical check supports a derivation; it does not replace a theorem. The original model adaptations, mathematical definitions and project calculations are distinguished below. Reference numbers link to the [same ordered report bibliography](../README.md#research-references-attribution-and-ai-disclosure).

### Notation and assumptions

| Final report | Equivalent notation retained in detailed derivations | Meaning |
| --- | --- | --- |
| $`R_{\mathrm{rr}},k_{\mathrm{rr}}`$ | $`R_r,k_r`$ | Robot interaction radius and gain. |
| $`R_{\mathrm{obs}},k_{\mathrm{obs}}`$ | $`R_o,k_o`$ | Obstacle/wall interaction radius and gain. |
| $`U_i(t)`$ | $`\mathcal A_i(t)`$ | Full eligible private-map target pool. The preliminary weighted-sum subset $`S_i(t)`$ may be its singleton selected target; the full pool is not assumed to be a singleton. |
| $`F_i^{\mathrm{base}},F_i^{\mathrm{disc}}`$ | $`F_{\mathrm{base},i},F_{\mathrm{disc},i}`$ | Total baseline/discovery forces; $`F_{\mathrm{target},i}`$ is only the added attraction. |
| $`C_{\mathrm{disc}},C_{\mathrm{base}}`$ | $`C_D,C_B`$ | Discovery and baseline coverage percentages. |
| $`H_k(z)`$ | $`B(z)`$ or $`H_o(x)`$ | A single radial potential Hessian; the complete collective Hessian is $`\nabla^2U`$. The pair block $`B`$ is evaluated at the robot separation. |
| $`V`$ | $`v`$ in the canonical two-robot derivation | Stacked velocities, not one robot's velocity. |
| $`X^{*},a^{*}`$ | Same symbols, with explicit braced stars | True equilibrium; finite decimal representatives have the certified representation error. |

Vector norms are Euclidean; matrix/derivative bounds use the induced Euclidean operator norm. $`N`$ counts robots, $`m\gt 0`$ is virtual mass, $`b\gt 0`$ damping, $`\epsilon\gt 0`$ the fixed regularizer, and $`\mathcal P`$ is the static sample set. Model parameters, $`x_i,v_i`$, cell sets and time indices are defined in [model development](Mathematical_Model_Development.md#2-workspace-and-information-assumptions) and [dynamics/repulsion](Mathematical_Model_Development.md#3-dynamics-and-regularized-repulsion). The [general theorem domain](General_Theoretical_Analysis.md#1-model-and-assumptions) requires collision-free positions, fixed active sets and separation from cutoffs; its ODE excludes caps, discrete updates, target changes and safety filters. The damped ODE is dissipative; only its potential forces are conservative on that domain.

### Equations (1)–(36)

| Report equation | Documentation and justification | Mathematical origin / supporting reference | Implementation or computational verification |
| --- | --- | --- | --- |
| (1) Position dynamics | [Model §3](Mathematical_Model_Development.md#3-dynamics-and-regularized-repulsion): velocity is position derivative. | Adopted damped deployment structure, [1](../README.md#ref-1). | [robots.py](../Code/robots.py), `advance` (discrete); [theoretical_analysis.py](../Code/theoretical_analysis.py), `fixed_field_trajectory` (ODE). |
| (2) Damped force balance | Model §3: positive mass and damping, with controller force specified. | Adopted structure from [1](../README.md#ref-1); project-selected values/caps. | `robots.advance`; both theoretical modules' `fixed_field_trajectory`. |
| (3) Regularized radial repulsion | Model §3: outward displacement, cubic denominator and epsilon. | Project adaptation of potential fields [1](../README.md#ref-1), not a verbatim paper equation. | [controllers.py](../Code/controllers.py), `repulsion`; force-direction/near-zero tests. |
| (4) Robot sum | Model §3: sum neighbors in the finite interaction range, excluding self. | Project finite-range adaptation of [1](../README.md#ref-1). | `controllers.baseline_forces`, robot summation. |
| (5) Obstacle/wall sum | Model §3: unweighted static boundary-sample sum and range. | Project sampling/regularization choice inspired by [1](../README.md#ref-1). | `controllers.baseline_forces`; [environment.py](../Code/environment.py), `Environment.__init__`. |
| (6) Baseline force | Model §3: add the two repulsive contributions. | Project combination of deployment ideas [1](../README.md#ref-1), [2](../README.md#ref-2). | `controllers.baseline_forces`. |
| (7) Discovery force | [Model §4](Mathematical_Model_Development.md#4-discovery-rule-as-a-selected-specialization): baseline plus target attraction. | Project controller extension inspired by [3](../README.md#ref-3). | [simulation.py](../Code/simulation.py), `run_simulation`, discovery branch. |
| (8) Nearest eligible target | Model §4: candidate definition, arg-min, tie and empty-set rules. | Project-specific private-map selection inspired by [3](../README.md#ref-3), not its full algorithm. | `controllers.discovery_target`; `simulation.update_local_maps`. |
| (9) Normalized attraction | Model §4: substitute singleton and inverse-distance weight; bounded by discovery gain. | Project-specific specialization, exploration motivation [3](../README.md#ref-3). | `controllers.discovery_force`; zero-gain and target tests. |
| (10) Coverage | [Model §6](Mathematical_Model_Development.md#6-numerical-implementation-and-evaluation): cumulative union/free-cell ratio. | Project evaluation definition using standard set cardinality. | `Environment.sense`; `validation.validate_result`. |
| (11) Between-controller improvement | Model §6: subtract final discovery/baseline percentages; distinguish within-run gain. | Project evaluation definition; no external equation claimed. | `experiments.run_metrics` supplies final coverages; [paired comparisons](../Results/experiments/paired_comparisons.csv) and fresh-audit subtraction verify the difference. |
| (12) Threshold time | Model §6: earliest sampled crossing; empty set means not reached. | Project evaluation definition; minimum of a finite sample set. | [experiments.py](../Code/experiments.py), `threshold_time`. |
| (13) Team travel | Model §6: sum consecutive center-displacement norms over robots and steps. | Standard sampled path-length definition selected for this project. | `experiments.run_metrics`, `np.diff`/norm/sum. |
| (14) Compatible potential | [General §2](General_Theoretical_Analysis.md#2-compatible-regularized-potential): radial integral, inactive branch and cutoff continuity. | Project antiderivative of (3), motivated by [1](../README.md#ref-1), [2](../README.md#ref-2). | `theoretical_analysis.radial_potential`. |
| (15) Potential gradient | General §2: fundamental theorem of calculus and radial chain rule. | Standard calculus applied to the project's regularized force. | `controllers.repulsion`; potential-gradient tests in [test_theory.py](../Code/test_theory.py). |
| (16) Collective potential | General §2: count unordered pairs once, plus each robot/sample term. | Project composition; potential-field background [1](../README.md#ref-1), [2](../README.md#ref-2). | `theoretical_analysis.potential_energy`. |
| (17) Collective ODE | [General §1](General_Theoretical_Analysis.md#1-model-and-assumptions): stack dynamics and substitute negative potential gradient. | Project consequence of (1), (2), (15), (16); [1](../README.md#ref-1). | Both theoretical modules' `fixed_field_trajectory`; baseline forces reused unchanged. |
| (18) Equilibrium conditions | General §1: set both state derivatives to zero. | Standard autonomous-system equilibrium definition. | Both `equilibrium_case` functions; force cancellation/root bracket. |
| (19) Mechanical energy | [General §3](General_Theoretical_Analysis.md#3-property-1-energy-dissipation-and-equilibrium-set-convergence): potential plus virtual kinetic energy. | Standard mechanical/Lyapunov definition, [1](../README.md#ref-1), [5](../README.md#ref-5). | Both `run_validation` functions, energy histories. |
| (20) Dissipation identity | General §3: chain rule, substitute ODE and cancel gradient work. | Project calculation using standard energy reasoning [5](../README.md#ref-5). | Both theory test files' continuous dissipation checks; energy-balance columns. |
| (21) Zero-dissipation invariant set | General §3: zero velocity must remain zero, requiring zero potential gradient. | Project identification for LaSalle, [5](../README.md#ref-5), [6](../README.md#ref-6). | Analytical statement; no numerical invariant-set algorithm claimed. |
| (22) Equilibrium-set limit | General §3: local smoothness, compact positive invariance, then LaSalle. | Application of established theorem [6](../README.md#ref-6), with [5](../README.md#ref-5). | Analytical theorem; numerical convergence supports but does not prove it. |
| (23) Hessian neighborhood bounds | [General §4](General_Theoretical_Analysis.md#4-property-2-local-asymptotic-stability): positive equilibrium Hessian and continuity. | Standard symmetric-Hessian argument; [7](../README.md#ref-7); explicit perturbation via [9](../README.md#ref-9). | Both `equilibrium_case` functions; saved certificates. |
| (24) Quadratic potential bounds | General §4: Taylor integral along the segment and integrate the Hessian inequalities. | Standard Taylor/strong-convexity argument [7](../README.md#ref-7), applied here. | Analytical inequality; certificate bounds supply its hypotheses. |
| (25) Relative Lyapunov energy | General §4: subtract equilibrium potential, add kinetic energy. | Standard Lyapunov construction [5](../README.md#ref-5), project potential. | Both `run_validation` functions, relative energy. |
| (26) Relative-energy derivative | General §4: constant equilibrium offset leaves the derivative in (20). | Project consequence of the energy calculation; [5](../README.md#ref-5). | Continuous theory dissipation tests and histories. |
| (27) Invariant energy sublevel | General §4: compactness, boundary lower bound and first-exit argument. | Standard energy-sublevel construction [5](../README.md#ref-5), [6](../README.md#ref-6), project constants. | Both `equilibrium_case` functions, radius/sublevel checks; no sampled-only invariance claim. |
| (28) Equilibrium isolation | General §4: gradient integral gives the strong-convexity lower bound. | Standard calculus/strong convexity [7](../README.md#ref-7); LaSalle [6](../README.md#ref-6). | Analytical inequality; not an independently implemented theorem prover. |
| (29) Symmetric interacting root | [Canonical §2](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#2-existence-of-an-interacting-equilibrium): reflections reduce force balance to one scalar root. | Project-specific calculation; interval-method background [8](../README.md#ref-8). | [multi_robot_theoretical_analysis.py](../Code/multi_robot_theoretical_analysis.py), `symmetric_bounds`, `equilibrium_case`, `Interval`. |
| (30) Radial Hessian | [Canonical §3](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#3-collective-positive-definite-hessian): differentiate the negative-force Jacobian. | Project derivative of the regularized potential, standard calculus. | `theoretical_analysis.potential_hessian`; collective force-Jacobian test. |
| (31) Pair radial/tangential entries | Canonical §3: horizontal separation diagonalizes (30). | Project specialization of (30), not a paper formula. | `symmetric_bounds`, `radial` and `tangent` expressions. |
| (32) Coupled block Hessian | Canonical §3: each pair contributes equal diagonal and opposite off-diagonal blocks. | Project collective chain-rule calculation. | `collective_hessian`; collective Jacobian regression test. |
| (33) Four eigenvalues | Canonical §3: common/relative coordinate modes diagonalize the blocks. | Project symmetry calculation and standard block linear algebra. | `symmetric_bounds`, eigenvalue intervals; numerical full-Hessian test. |
| (34) Collective Lipschitz bound | [Canonical §4](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#4-rigorous-arithmetic-and-hessian-neighborhood-bounds): source derivative bounds, distance margins and difference-map cubed norm. | Project-specific bound; rigorous enclosure background [8](../README.md#ref-8). | `equilibrium_case` interval `bound`, upward rounding to 276. |
| (35) Certified Hessian inequalities | Canonical §4: Weyl perturbation bound and outward conservative rounding. | Established inequality [9](../README.md#ref-9), project interval values. | `equilibrium_case`, `alpha`/`beta`; certificate and neighborhood tests. |
| (36) Certified energy sublevel | [Canonical §5](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#5-energy-dissipation-invariant-sublevel-and-local-convergence): substitute certified lower bound and radius into (27). | Project constants within the established Lyapunov/LaSalle argument [5](../README.md#ref-5), [6](../README.md#ref-6). | `equilibrium_case`, `sublevel`/`boundary`; initial-energy interval and recovery checks. |

Equations (21), (22), (24) and (28) are analytical statements rather than executable algorithms. The other 32 rows have a direct numerical expression, postprocessing record or explicit certificate check; none of those computations upgrades a sampled trajectory into a proof.

### Unnumbered certified expressions

The canonical derivation now displays the exact rational bracket, outward-rounded endpoint force intervals and all four outward-rounded eigenvalue intervals. The report's shorter intervals enclose these values; its ascending eigenvalue labels differ from the implementation's mode order. [Canonical §4](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#4-rigorous-arithmetic-and-hessian-neighborhood-bounds) supplies all cutoff/clearance margins, explicit radial derivatives, $`\lVert J\rVert_2=\sqrt{2}`$, the factor $`2\sqrt{2}`$, the collective bound below 276 and the resulting perturbation bound 0.276. [Canonical §5](../Results/theoretical_validation_multi_robot/mathematical_derivation.md#5-energy-dissipation-invariant-sublevel-and-local-convergence) supplies the initial-energy upper bound $`6.872270075227215\times10^{-8}\lt 6.873\times10^{-8}\lt c`$.

The report's notation $`\nabla^2U(X^{*})`$ and code's collective Hessian refer to the same four-dimensional object. The single-source Hessian and one-robot Hessian must not be substituted for it. The wider report margins and rounded coordinates are consistent with the tighter certificates; decimal representatives are not asserted to be exact roots.
