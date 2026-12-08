# General Theoretical Analysis

This document gives the two continuous-time baseline results used in Section III of the final report: mechanical energy dissipation with conditional convergence to the equilibrium set, and local asymptotic stability of a certified equilibrium. The analysis is valid for an arbitrary number of robots when the assumptions below hold. It does not assert those assumptions for every exploration trajectory.

Concrete constructions are documented in the [earlier single-robot verification](Single_Robot_Equilibrium_Verification.md) and the [canonical interacting two-robot derivation](../Results/theoretical_validation_multi_robot/mathematical_derivation.md). The latter is the final report's interacting example. The [model development](Mathematical_Model_Development.md) explains the relationship to the research literature.

## 1. Model and assumptions

Let $`X=(x_1,\ldots,x_N)\in\mathbb R^{2N}`$ and $`V=(v_1,\ldots,v_N)`$. Write $`b`$ for the positive damping coefficient, also denoted $`\nu`$ in the original research notes. Analyze

```math
\dot X=V,\qquad m\dot V=-\nabla U(X)-bV,\qquad m\gt 0,\ b\gt 0.
```

Obstacle and wall samples are fixed, and gains and interaction radii are constant. Work in an open collision-free configuration domain $`D`$ with positive body clearances and positive distance from every interaction cutoff. Every robot-pair and robot-to-sample active set is fixed on the region of interest. These conditions exclude both collisions and the nonsmooth cutoff surfaces.

The potential force $`-\nabla U`$ is conservative on each smooth fixed-active-set region. The complete system with $`b\gt 0`$ is dissipative, not conservative: damping removes mechanical energy.

The force is the unchanged baseline force from `controllers.baseline_forces`. Acceleration caps, velocity caps, Euler updates, position projections, collision resets, discovery targets and Robotarium safety filters are absent from this continuous model. The numerical validation integrates this ODE separately; it does not silently replace the original simulator's dynamics.

An equilibrium satisfies $`\nabla U(X^{*})=0`$ and $`V^{*}=0`$; both conditions follow by setting the two state derivatives to zero.

## 2. Compatible regularized potential

For gain $`k\geq0`$, radius $`R\gt 0`$ and $`\epsilon\gt 0`$, define

```math
\phi_{k,R}(r)=k\int_r^R\frac{s}{s^3+\epsilon}\,ds,\qquad 0\le r\lt R.
```

```math
\phi_{k,R}(r)=0,\qquad r\ge R.
```

This integral is an exact definition. SciPy quadrature evaluates it for numerical diagnostics. It is not the unregularized approximation $`k/r`$.

For $`0\lt r\lt R`$, the fundamental theorem of calculus gives

```math
\phi'_{k,R}(r)=-\frac{kr}{r^3+\epsilon}.
```

With $`z=x-p`$ and $`r=\lVert z\rVert`$, the chain rule gives

```math
-\nabla_x\phi_{k,R}(\lVert x-p\rVert)
=-\phi'_{k,R}(r)\frac{z}{r}
=k\frac{x-p}{\lVert x-p\rVert^3+\epsilon}.
```

This is exactly the implemented active repulsive summand. For $`r\gt R`$, both the gradient and force vanish. At $`r=R`$ the potential is continuous, but its inner radial derivative is $`-kR/(R^3+\epsilon)`$ and its outer derivative is zero. For positive gain it is not differentiable there. The implementation includes the force at equality; the smooth theorem therefore excludes equality.

Count every unordered robot pair once:

```math
U(X)=\sum_{i\lt j}\phi_{k_r,R_r}(\lVert x_i-x_j\rVert)
+\sum_{i=1}^N\sum_{p\in\mathcal P}\phi_{k_o,R_o}(\lVert x_i-p\rVert).
```

Differentiation of a pair term yields equal and opposite forces on its two robots. Counting ordered pairs twice would incorrectly double the robot force. Sample terms are included once per robot and point. This matches the unweighted discrete sample sum in the implementation, rather than a continuous obstacle-surface integral.

On the specified domain, all contributing distances are positive and active sets are fixed, so $`U`$ is smooth and the ODE is locally Lipschitz. Unique local classical solutions exist. Regularization makes the potential finite even at zero distance: it is not an infinite collision barrier. Positive invariance of a collision-free region is a separate requirement.

## 3. Property 1: energy dissipation and equilibrium-set convergence

### Statement

Suppose the model assumptions hold and there is a nonempty compact positively invariant set $`K\subset D\times\mathbb R^{2N}`$. All trajectories under consideration start in $`K`$. Define

```math
E(X,V)=U(X)+\frac m2\lVert V\rVert^2.
```

Then energy is nonincreasing, with

```math
\dot E=-b\lVert V\rVert^2=-b\sum_{i=1}^N\lVert v_i\rVert^2\leq0.
```

Let

```math
\mathcal E_K=\{(X,0)\in K:\nabla U(X)=0\}.
```

The trajectories approach this equilibrium set:

```math
\lim_{t\to\infty}\mathrm{dist}((X(t),V(t)),\mathcal E_K)=0.
```

This is not a statement of convergence to a unique point, global optimality or complete coverage.

### Dissipation proof

Along a classical solution,

```math
\dot E=\nabla U(X)^TV+mV^T\dot V.
```

```math
\dot E=V^T\nabla U(X)+V^T(-\nabla U(X)-bV).
```

```math
\dot E=-b\lVert V\rVert^2.
```

The cancellation uses the collective potential with the correct pair count. Since $`b\gt 0`$, zero dissipation requires every velocity to vanish. Potential energy alone need not be nonincreasing; the conclusion concerns potential plus kinetic energy.

### Invariance argument

Compactness of $`K`$, positive invariance and the smooth vector field keep solutions in a compact subset of the ODE domain and extend them for all future time. Apply LaSalle's invariance principle to $`E`$ on $`K`$.

The zero-derivative set is $`Z=\{(X,V)\in K:V=0\}`$. A trajectory that remains in $`Z`$ has constant position because $`\dot X=0`$. It must also satisfy $`\dot V=0`$, which requires $`\nabla U(X)=0`$. Conversely, every $`(X,0)`$ with $`\nabla U(X)=0`$ is an equilibrium. Thus the largest invariant subset of $`Z`$ is exactly $`\mathcal E_K`$, yielding the stated limit.

In particular, velocity and potential gradient tend to zero on these trajectories, but the argument does not select a particular equilibrium when the critical set contains several points or a continuum. Finite integral of squared speed, obtained from decreasing bounded energy, is not sufficient by itself to establish all these conclusions; the regularity and invariant-domain hypotheses supply the missing conditions.

## 4. Property 2: local asymptotic stability

### Sufficient condition

Suppose $`\nabla U(X^{*})=0`$, $`U`$ is twice continuously differentiable near $`X^{*}`$ and

```math
H^{*}=\nabla^2U(X^{*})\succ0.
```

Assume a sufficiently small position ball is inside the smooth collision-free fixed-active-set domain. This positive-definite-Hessian condition is stronger and more explicit than simply calling a configuration a strict local minimum.

By continuity there are $`\rho\gt 0`$ and constants $`0\lt \alpha\leq\beta`$ such that, on the closed position ball,

```math
\alpha I\preceq\nabla^2U(X)\preceq\beta I.
```

### Quadratic energy bounds

Let $`p=X-X^{*}`$. Taylor's integral formula and $`\nabla U(X^{*})=0`$ give

```math
U(X)-U(X^{*})=\int_0^1(1-s)p^T\nabla^2U(X^{*}+sp)p\,ds.
```

Therefore

```math
\frac\alpha2\lVert p\rVert^2\leq U(X)-U(X^{*})\leq\frac\beta2\lVert p\rVert^2.
```

The relative mechanical energy

```math
W(X,V)=U(X)-U(X^{*})+\frac m2\lVert V\rVert^2
```

satisfies

```math
\frac\alpha2\lVert p\rVert^2+\frac m2\lVert V\rVert^2
\leq W\leq
\frac\beta2\lVert p\rVert^2+\frac m2\lVert V\rVert^2,
\qquad \dot W=-b\lVert V\rVert^2\leq0.
```

It is positive definite relative to $`(X^{*},0)`$. Arbitrarily small sufficiently low sublevels provide Lyapunov stability.

### Compact invariant neighborhood

Choose $`0\lt c\lt \alpha\rho^2/2`$ and define

```math
K_c=\{(X,V):\lVert X-X^{*}\rVert\leq\rho,\ W(X,V)\leq c\}.
```

This set is closed and bounded: position is bounded by $`\rho`$ and kinetic energy bounds velocity by $`\sqrt{2c/m}`$. On the position boundary,

```math
W\geq\frac\alpha2\rho^2\gt c.
```

Thus $`K_c`$ lies strictly inside the position ball. A first-exit argument and $`\dot W\leq0`$ prevent exit through either the position boundary or the energy boundary. The compact set remains in the smooth domain, so solutions starting in it exist for all future time and remain collision-free with unchanged active sets.

### Isolation and attraction

The gradient satisfies

```math
p^T\nabla U(X)=\int_0^1p^T\nabla^2U(X^{*}+sp)p\,ds
\geq\alpha\lVert p\rVert^2.
```

Consequently $`\nabla U(X)=0`$ in the ball implies $`p=0`$. There is no competing critical point there. In $`K_c`$, the largest invariant subset of $`\dot W=0`$ is the single point $`(X^{*},0)`$. LaSalle yields attraction to that point. Together with Lyapunov stability, this proves local asymptotic stability.

The bound is local. It supplies neither global collision avoidance nor attraction from arbitrary configurations. The [single-robot](Single_Robot_Equilibrium_Verification.md) and [two-robot](../Results/theoretical_validation_multi_robot/mathematical_derivation.md) examples explicitly construct the required neighborhoods.

## 5. Why this does not prove discovery convergence

For one fixed target $`q`$, the normalized attraction has the compatible radial potential

```math
\psi(r)=k_d\left(r^2/(2\epsilon)+\epsilon/2\right),\qquad 0\leq r\leq\epsilon.
```

```math
\psi(r)=k_dr,\qquad r\geq\epsilon,\qquad r=\lVert x-q\rVert.
```

Its value and first derivative agree at the join and its negative gradient gives $`k_d(q-x)/\max(r,\epsilon)`$. The second radial derivative changes at the join, so a twice-differentiable theorem still requires attention to that boundary.

The actual discovery controller repeatedly changes its target using private maps. Even a frozen map can produce nearest-target switching as position changes. A time-dependent potential adds a partial-time derivative to the energy balance, and target updates can change the potential. Constant discovery scaling alone does not remove these issues.

Hard cutoff switching, norm caps, discrete integration, global safety resets and Robotarium filtering are also outside this proof. Between finitely many transversal cutoff crossings, one could concatenate smooth-region energy identities because the potential is continuous; this observation does not establish a global nonsmooth-system invariance theorem.

## 6. Attribution and evidence

Howard, Matarić and Sukhatme's potential-field deployment and energy reasoning motivate this damped model. Schwager, Rus and Slotine provide related gradient-system and invariance techniques, but their first-order controller is not the second-order ODE proved here. The regularized integral, explicit domains and concrete certificate calculations are project-specific adaptations and derivations.

Analytical technique references:

- Russ Tedrake, *Underactuated Robotics*, [Lyapunov Analysis](https://underactuated.csail.mit.edu/lyapunov.html): energy, Lyapunov stability, invariant sublevels and LaSalle.
- J. P. LaSalle, “Some Extensions of Liapunov's Second Method,” *IRE Transactions on Circuit Theory* 7(4), 520–527, 1960, [DOI](https://doi.org/10.1109/TCT.1960.1086720). The [university-hosted reprint](https://www.et.byu.edu/~beard/papers/library/LaSalle60a.pdf) provides an additional source; the compact-domain formulation above is stated explicitly rather than attributed to an unverified theorem number.
- S. Boyd and L. Vandenberghe, *Convex Optimization*, 2004, [author-hosted book](https://stanford.edu/~boyd/cvxbook/): positive Hessians, strong convexity and quadratic estimates.
- N. J. Higham, [Eigenvalue Inequalities for Hermitian Matrices](https://nhigham.com/2021/03/09/eigenvalue-inequalities-for-hermitian-matrices/), 2021: the spectral perturbation bound used in the numerical certificates.
- S. M. Rump, “Verification methods: Rigorous results using floating-point arithmetic,” *Acta Numerica* 19, 287–449, 2010, [DOI](https://doi.org/10.1017/S096249291000005X): verification and enclosure background. The project's implementation instead uses its own rational intervals and integer-square-root enclosures; it is not Rump's software or an interval ODE solver.

The [model document](Mathematical_Model_Development.md#references-and-attribution) gives full model-paper citations. Executable counterparts are [potential and Hessian calculations](../Code/theoretical_analysis.py), [interacting certificate arithmetic](../Code/multi_robot_theoretical_analysis.py) and [theory tests](../Code/test_theory.py). Numerical trajectories support consistency; they do not replace the arguments above.

ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16). The project records include review, tests and checks of the generated material; this disclosure does not by itself establish course permission for any particular use.
