# Research and Implementation Verification

This document connects the finalized model, proofs and reported outcomes to inspectable source and saved evidence. It separates completed verification records from checks performed during the documentation update. It does not certify unexamined requirements, authorize AI use or assign a grading outcome.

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

The two-robot certificate uses exact rational intervals, sign-certified bisection and integer-square-root enclosures. Exported interval endpoints are rounded outward. Its four collective eigenvalue formulas include the off-diagonal pair blocks and the negative tangential pair curvature. The pair Hessian Lipschitz estimate includes the difference-map factor $2\sqrt2$; a per-robot block test alone would not certify the collective Hessian.

Re-evaluation of the saved bracket during documentation review gives endpoint forces of opposite sign, the recorded positive eigenvalue intervals and a collective Lipschitz enclosure of approximately [275.3856300815619, 275.3856300815620]. Thus 276 is conservative. The resulting $0.574I\preceq H\preceq4.641I$ bound on the radius-0.001 ball supports $c=1.435\times10^{-7}<2.87\times10^{-7}$. The saved initial energy upper bound is below $6.873\times10^{-8}<c$.

The saved trajectory's dissipation-rate column agrees with $-1.5\sum_i\|v_i\|^2$. This check, the small numerical balance residual and recovery error support consistency; the ODE integration is not an interval-enclosed trajectory proof. Tiny negative relative energies and positive increments at roundoff scale are retained rather than hidden.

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

Pytest is an optional test runner, installed separately; unittest is included with Python. For the documented Anaconda `readline` crash, use the [process-local workaround](../README.md#installation-and-environment-setup). This documentation-only update did not rerun the simulation-based suite; the count above is the verified recorded result, and source inspection confirms 68 test methods.

## 5. Historical fixtures, paths and hashes

The required original regression fixtures are the [preservation manifest](../Results/experiments/preservation.json) and `parameters.json`, `coverage.csv`, `robot_positions.csv` under each of [baseline](../Results/baseline/) and [discovery](../Results/discovery/). Historical replay also reads the canonical experiment data hierarchy, including discovery maps/targets and safety records where applicable.

Older parameter keys are retained in JSON and mapped to current configuration names during replay. Older absolute output references can be resolved against the canonical hierarchy; newly generated experiment metadata uses appropriate repository-relative paths. None of those compatibility rules changes controller equations or stored numerical values.

The [interacting artifact manifest](../Results/theoretical_validation_multi_robot/artifact_manifest.json), [verification record](../Results/theoretical_validation_multi_robot/verification.json) and [reproduction check](../Results/theoretical_validation_multi_robot/reproduction_check.json) describe the files and executions when recorded. The approved later attribution comments, README improvements, editorial documentation and recovery-figure update necessarily change some file bytes. The manifests retain their original hashes instead of implying that later versions produced earlier records.

A byte-hash mismatch is therefore a provenance/version question, not by itself evidence of a numerical regression. The current documentation update preserves executable source, certificates, numerical data, videos and historical manifests. Its new Markdown files do not retrospectively change earlier execution evidence.

The single-robot certificate's local research-note path is likewise a historical provenance field. The public single-robot document explains that proof without changing the certificate or publishing the internal folder.

## 6. Public evidence and local archives

Public evidence includes the original numerical histories, experiment tables, theory CSVs/certificates, selected figures and five MP4s. The [README documentation index](../README.md#technical-documentation) provides navigation. Public Robotarium evidence is a compact aggregate and selected figures/videos; its full historical raw hierarchy is not included.

The local Robotarium backup was found and inspected during documentation preparation. It contains installation/example records, raw controller histories/inputs/maps, five-seed statistics, auxiliary trials and verification records. Its numerical aggregate matches the public CSV apart from path metadata. The archived projected-point summary supports the reported $9.60918\times10^{-10}$ final error. A fresh clone cannot read that private backup, so absent files are not presented as working public links.

The original research PDFs, working notes, development command checks, environment backups, machine caches and submission planning stay local. The paper PDFs are research references rather than computational inputs. The final report PDF used for this review was supplied separately; a LaTeX source was not located in the project or relevant available downloaded archives. Public documentation does not claim to have reviewed a source file that was unavailable.

## 7. Figure and video reproducibility

The current approved workspace, travel and interacting-recovery PNGs are 600-DPI report exports made with a separate temporary renderer. The canonical plotting modules still produce the earlier presentation. All underlying geometry, bar values and trajectory samples were checked when the revisions were approved. Adding a standalone renderer is a separate recommended change, not part of this documentation-only update.

The five existing MP4 paths, sizes and streams were inspected and the files were decoded with FFmpeg during this documentation review. No videos were regenerated. Decoding verifies readable encoded streams; it is not a claim that browser playback or every hosting interface was tested. Metadata and byte counts are listed in the [video table](../README.md#simulation-videos).

## 8. Attribution and limits of the review

Complete model references are in [model development](Mathematical_Model_Development.md#references-and-attribution); analytical sources are in [general theory](General_Theoretical_Analysis.md#6-attribution-and-evidence); platform sources are in [Robotarium validation](Robotarium_Validation.md#8-references-limitations-and-disclosure). Publisher metadata, accessible source material and local research copies were distinguished rather than treating a DOI landing page as unrestricted full-text verification.

The proofs establish a conditional continuous-model result and specific local certificates. The comparative data establish outcomes for the measured settings. Neither establishes global coverage, hardware safety, a general discovery stability theorem or measured energy efficiency.

ChatGPT and OpenAI Codex assisted with code, mathematical derivations, figures, report editing and references. The final report records review and checks of generated material. Disclosure reports actual assistance and does not itself resolve course-policy permission for every use.
