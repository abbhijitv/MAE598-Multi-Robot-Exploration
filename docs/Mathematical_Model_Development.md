# Mathematical Model Development

This document explains how the selected literature led to the implemented exploration model. It separates source techniques, preliminary alternatives and the final project choices. The original research notes remain unchanged locally; this is a finalized technical account, not a reproduction of a complete published controller.

## 1. Research foundations and decisions

| Foundation | Idea retained | Difference in this project |
| --- | --- | --- |
| Howard, Matarić and Sukhatme (2002) | Local robot/obstacle repulsion and damped second-order deployment. | Finite-range regularized forces, sampled circle/wall geometry, Euclidean norm caps and a separate swept-disk safeguard. |
| Liu and Lyons (2015) | Grid-based exploration history and attraction toward unexplored space. | A nearest eligible private-map target, normalized attraction and constant scaling; no explored-cell repulsion, vortex field, noise, map exchange or communication-loss protocol. |
| Schwager, Rus and Slotine (2011) | Gradient costs, Lyapunov/LaSalle reasoning and the distinction between local and global deployment. | Their generalized cost and first-order controller are not implemented. The project derives a compatible potential for its own second-order baseline and proves the scoped results separately. |

The hypothetical application is inspection of an unfamiliar warehouse within known bounds. Repulsion-only deployment spreads the team but can stop with free space unexplored. The extension uses each robot's exploration history to provide an ongoing local objective. It is an implementation and comparison of selected ideas; potential fields and unexplored-space attraction are not new inventions of this project.

Preliminary plans considered coverage-dependent gains, summing multiple unexplored cells, map sharing, dispersed starts and rooms/doorways. The final implementation selects a smaller model. Unselected options are not completed features or additional experimental evidence.

## 2. Workspace and information assumptions

Robots are disks in a bounded rectangle. Circular obstacles and walls are static. Coverage uses free grid-cell centers; geometric collision checks use the continuous disk/circle model. The current workspace is 20 × 20 units, grid side 0.25, with five radius-0.2 robots. [The workspace figure](../Results/workspace_model.png) depicts the actual seed-598 initial centers, ranges and inter-robot distance.

Each robot knows its own pose and the common bounds/grid frame. It receives nearby robot and sampled obstacle information for repulsion. It retains two private Boolean maps: locally known free cells and privately explored cells. Maps are not exchanged, and global team coverage is used only for evaluation.

Occupancy is classified within 5 units, whereas exploration is counted within 2.5 units. This additional lookahead assumption supplies known-free but unexplored targets. Both observations are ideal disks without noise or occlusion; the model can reveal cells behind an obstacle within range. It is not an implemented range scanner or localization algorithm. Howard's ability to operate without global localization does not imply this grid implementation makes the same assumption.

Nominal decisions are local. The team-wide swept-motion guard and Robotarium's centralized barrier QP are separate centralized safety mechanisms. The complete execution should not be described as fully distributed collision avoidance.

## 3. Dynamics and regularized repulsion

For $`i=1,\ldots,N`$, let $`x_i,v_i\in\mathbb R^2`$, mass $`m\gt 0`$ and damping $`b\gt 0`$:

```math
\dot x_i=v_i,\qquad m\dot v_i=F_i-bv_i.
```

This damped virtual-mass structure follows the deployment model. Gains and limits are simulation tuning parameters, not calibrated physical robot properties.

For a robot or sample at $`p`$, define the project-specific regularized summand

```math
f_k(x_i,p)=k\frac{x_i-p}{\lVert x_i-p\rVert^3+\epsilon},\qquad \epsilon=10^{-6}.
```

The vector points away from the source. The regularizer is added to the cubic denominator, not used to normalize the repulsion to a unit vector. It ensures finite evaluation but does not prove collision avoidance. Coincident centers yield zero offset and are excluded by valid initial body geometry.

With $`d_{ij}=\lVert x_i-x_j\rVert`$,

```math
F_{\mathrm{rr},i}=\sum_{j\ne i,\ d_{ij}\leq R_r}f_{k_r}(x_i,x_j),\qquad R_r=4,\ k_r=2.
```

Let $`\mathcal P`$ be the fixed obstacle/wall sample set:

```math
F_{\mathrm{obs},i}=\sum_{p\in\mathcal P,\ \lVert x_i-p\rVert\leq R_o}f_{k_o}(x_i,p),\qquad R_o=2.
```

Perimeters and walls are sampled at intervals of at most 0.5 unit. The sum has no arc-length quadrature weights, so sample density changes aggregate repulsion. The default $`k_o=0.50`$ differs from the saved report experiments and certificates, which explicitly use 0.35.

The baseline is

```math
F_{\mathrm{base},i}=F_{\mathrm{rr},i}+F_{\mathrm{obs},i}.
```

It contains no exploration-history objective. A robot may stop because active forces balance or because all finite-range forces vanish; neither observation proves an isolated attractive equilibrium.

## 4. Discovery rule as a selected specialization

An earlier design allowed a general family

```math
F_{\mathrm{target},i}=k_d s(c)\sum_{q\in S_i(t)}w(q,x_i)(q-x_i).
```

The selected subset $`S_i(t)`$ and weights were open design choices. This preliminary subset notation is distinct from the final report's eligible pool $`U_i(t)`$, denoted $`\mathcal A_i(t)`$ below. In the final implementation define the eligible candidate set

```math
\mathcal A_i(t)=\{q:\ q\text{ is privately known free and not privately explored},\ \lVert q-x_i\rVert\leq R_d\}.
```

When it is nonempty,

```math
q_i^{*}=\underset{q\in\mathcal A_i(t)}{\mathrm{arg\,min}}\lVert q-x_i\rVert,
\qquad
S_i(t)=\{q_i^{*}\},\quad s(c)=1,\quad
w(q_i^{*},x_i)=\frac1{\max(\lVert q_i^{*}-x_i\rVert,\epsilon)}.
```

Substitution gives exactly

```math
F_{\mathrm{target},i}=k_d\frac{q_i^{*}-x_i}{\max(\lVert q_i^{*}-x_i\rVert,\epsilon)},\qquad k_d=1.2.
```

Thus the nearest-target equation is an exact selectable special case of the project's open weighted-sum family. It is not algebraically equivalent to summing a fixed larger candidate set, nor is it Liu and Lyons' complete algorithm.

For distance at least epsilon its magnitude is $`k_d`$; below epsilon it decreases linearly with the offset, so it is bounded by $`k_d`$. This normalization differs from acceleration and velocity caps. Empty candidate sets give zero attraction. Exact distance ties use flattened grid row/column order. The target is recomputed at every step without path planning or commitment.

Finally,

```math
F_{\mathrm{disc},i}=F_{\mathrm{base},i}+F_{\mathrm{target},i}.
```

A zero discovery gain reproduces baseline motion. Private maps allow re-exploration of regions visited by teammates. The gain 1.2 is a selected engineering value, not a paper-supplied constant or an experimentally established optimum. Although scaling is constant, changing maps and targets make the discovery field time-dependent.

## 5. Compatible potential and source reconciliation

The exact potential for the regularized active summand is

```math
\phi_{k,R}(r)=k\int_r^R\frac{s}{s^3+\epsilon}\,ds\quad(0\leq r\lt R),
\qquad \phi_{k,R}(r)=0\quad(r\geq R).
```

The [general analysis](General_Theoretical_Analysis.md) differentiates it, counts robot pairs once and states the smooth-domain assumptions. A bare positive or negative inverse-distance expression cannot be substituted without changing the regularization and cutoff behavior.

The earlier research notes recorded apparent sign/convention issues in source equations. The implemented repulsion is fixed by the explicit outward vector above; its potential is derived from that force rather than inferred from a printed sign. In Liu and Lyons' typeset repulsive expression, $`h_{\mathrm{rep}}(c)=ck_{\mathrm{rep}}`$ occurs in the denominator. Its reciprocal effect resolves the early note's apparent scaling contradiction. That coverage-dependent scaling is not implemented. Their displayed damping arrangement also should not be copied without checking conventions against this project's explicitly dissipative equation.

These distinctions explain adaptation choices; they are not changes to the published papers or claims of reproducing every source equation. Schwager's first-order deployment result and Liu and Lyons' changing exploration field do not automatically prove this project's second-order switching discovery system.

## 6. Numerical implementation and evaluation

The exploration simulator applies norm-limited acceleration, then norm-limited updated velocity, then position stepping. A common swept-disk safety factor can shorten every simultaneous displacement and reset all velocities. Such stops are exceptions to the nominal acceleration-change bound. The continuous proofs exclude these modifications.

Let $`G_f`$ be the free cell centers and $`E(t)`$ the union sensed at recorded states:

```math
C(t)=100\frac{|E(t)|}{|G_f|},\qquad
D=\sum_{i=1}^N\sum_{k=1}^K\lVert x_i(t_k)-x_i(t_{k-1})\rVert.
```

Coverage includes sensing at time zero, ignores repeated visits to the same team-evaluated cell and never decreases. It is a grid-center metric, not exact continuously observed area. Threshold times are first sampled crossings without interpolation. Between-controller improvements are percentage-point differences; the CSV's within-run gain $`C(T)-C(0)`$ is a different quantity.

The remaining report metrics are defined by

```math
\Delta C=C_{\mathrm{disc}}(T)-C_{\mathrm{base}}(T),\qquad
 t_\alpha=\min\{t_k:C(t_k)\ge\alpha\},\qquad t_k=k\Delta t.
```

Here $`T`$ is the horizon, $`K`$ the number of steps, $`t_k`$ a recorded time and $`\alpha\in\{50,75,90\}`$ a coverage percentage. An empty threshold set is recorded as not reached. These are project evaluation definitions; they are not a controller convergence theorem. For $`n=5`$ seeds, the arithmetic mean and sample standard deviation use $`\bar C=n^{-1}\sum_{\ell=1}^n C_\ell`$ and $`s_C^2=(n-1)^{-1}\sum_{\ell=1}^n(C_\ell-\bar C)^2`$. Linearity gives $`\overline{\Delta C}=\bar C_{\mathrm{disc}}-\bar C_{\mathrm{base}}`$ before rounding.

The discovery comparison holds physical settings and starts fixed but compares different use of exploration information. It does not isolate attraction from occupancy-lookahead use. Travel measures distance, not energy consumption. The [methodology](Simulation_Methodology.md) documents the actual experiments and all configuration distinctions.

## References and attribution

1. A. Howard, M. J. Matarić and G. S. Sukhatme, “Mobile Sensor Network Deployment using Potential Fields: A Distributed, Scalable Solution to the Area Coverage Problem,” *Distributed Autonomous Robotic Systems 5*, 299–308, 2002. [Publisher/DOI](https://doi.org/10.1007/978-4-431-65941-9_30).
2. M. Schwager, D. Rus and J.-J. Slotine, “Unifying geometric, probabilistic, and potential field approaches to multi-robot deployment,” *The International Journal of Robotics Research* 30(3), 371–383, 2011. [Publisher/DOI](https://doi.org/10.1177/0278364910383444). The journal year is 2011; the earlier online publication date is not a different algorithm.
3. T.-M. Liu and D. M. Lyons, “Leveraging area bounds information for autonomous decentralized multi-robot exploration,” *Robotics and Autonomous Systems* 74, Part A, 66–78, 2015. [Publisher/DOI](https://doi.org/10.1016/j.robot.2015.07.002).
4. S. Brorson, *Numerically Solving Ordinary Differential Equations*, [Section 7.2: Symplectic Euler](https://math.libretexts.org/Bookshelves/Differential_Equations/Numerically_Solving_Ordinary_Differential_Equations_%28Brorson%29/07%3A_Symplectic_integrators/7.02%3A_Symplectic_Euler). The implemented velocity-first ordering is related to this method; damping, clipping and resets preclude claiming the full simulator is symplectic.

Local paper copies supported the research review but are neither runtime inputs nor required public attachments. Publisher links identify the works; availability of bibliographic metadata does not imply unrestricted full-text access or permission to redistribute a PDF.

Code counterparts: [controllers](../Code/controllers.py), [robot update](../Code/robots.py), [environment](../Code/environment.py), [private-map simulation](../Code/simulation.py). NumPy and other imported libraries retain their own authorship and licenses, as listed in the [software attribution](../README.md#research-references-attribution-and-ai-disclosure).

ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16). The student reviewed and checked the generated material, as disclosed in the final report. This acknowledgement records actual assistance without asserting that disclosure alone establishes permission under a course policy.
