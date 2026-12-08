# Single-Robot Equilibrium Verification

This earlier analytical example verifies the assumptions of the [general continuous-time baseline theorem](General_Theoretical_Analysis.md). It remains useful because symmetry permits transparent calculations. The final report's interacting demonstration is the separate [two-robot certificate](../Results/theoretical_validation_multi_robot/mathematical_derivation.md); the one-robot example is not a substitute for robot-pair coupling analysis.

The [saved certificate](../Results/theoretical_validation/equilibrium_certificate.json), [parameters](../Results/theoretical_validation/parameters.json), [history](../Results/theoretical_validation/fixed_field_history.csv) and [summary](../Results/theoretical_validation/summary.json) preserve the original results. The certificate's local `proof_source` is historical provenance; this public document supplies the corresponding explanation without changing that JSON.

## 1. Geometry and exact equilibrium

Use the square $`[0,3]^2`$, one radius-0.2 robot and no circular obstacles. The existing boundary sampler with spacing 0.5 produces 24 distinct wall points. Retain wall gain $`k_o=0.35`$, range $`R_o=2`$, regularizer $`\epsilon=10^{-6}`$, mass $`m=1`$ and damping $`b=1.5`$. These are a separate theoretical configuration; the main `Config()` obstacle gain is 0.50.

Set $`x^{*}=(1.5,1.5)`$ and $`v^{*}=0`$. Twenty wall points are active. The four corners are inactive. Active distances and multiplicities are:

| Distance | Number of samples |
| --- | ---: |
| $`3/2`$ | 4 |
| $`\sqrt{5/2}`$ | 8 |
| $`\sqrt{13/4}`$ | 8 |

Every active point has an opposite point with equal distance and gain. Their force vectors cancel exactly in real arithmetic. Thus $`F(x^{*})=0`$, proving equilibrium existence without relying on a numerical residual. The saved floating-point force norm is approximately $`1.39\times10^{-17}`$.

## 2. Hessian and strict local minimum

For an active source, put $`z=x-o`$ and $`r=\lVert z\rVert`$. Differentiating the compatible potential gives

```math
H_o(x)=k_o\left[\frac{3rzz^T}{(r^3+\epsilon)^2}-\frac I{r^3+\epsilon}\right].
```

At the center, each shell's fourfold symmetry makes its contribution isotropic. For a shell of $`M`$ points, $`\sum zz^T=(Mr^2/2)I`$, so its contribution is

```math
\frac{Mk_o}{2}\frac{r^3-2\epsilon}{(r^3+\epsilon)^2}I.
```

Therefore $`H(x^{*})=\lambda I`$, where

```math
\lambda=k_o\left[2f(3/2)+4f(\sqrt{5/2})+4f(\sqrt{13/4})\right],
\qquad f(r)=\frac{r^3-2\epsilon}{(r^3+\epsilon)^2}.
```

Every active $`r^3\gt 2\epsilon`$, proving positivity. Numerical evaluation gives $`\lambda\approx0.800529514834`$.

A strict analytic enclosure avoids treating the rounded eigenvalue as proof. For $`t\geq0`$,

```math
\frac{1-2t}{(1+t)^2}\geq1-4t,
```

because the difference after multiplying by $`(1+t)^2`$ is $`7t^2+4t^3\geq0`$. With $`t=\epsilon/r^3`$,

```math
\frac1{r^3}-\frac{4\epsilon}{r^6}\leq f(r)\lt \frac1{r^3}.
```

Using $`r\geq1.5`$, $`(\sqrt{5/2})^3\lt 4`$ and $`(\sqrt{13/4})^3\lt 6`$ gives

```math
\lambda\gt 0.35\left[\frac2{1.5^3}+\frac44+\frac46-\frac{40\epsilon}{1.5^6}\right]\gt 0.79,
\qquad
\lambda\lt 0.35\frac{10}{1.5^3}\lt 1.04.
```

Thus this equilibrium is a strict isolated local minimum once the neighborhood bounds below are established.

## 3. Smooth collision-free neighborhood

Choose $`\rho=0.01`$. Every active distance stays below $`\sqrt{13/4}+0.01\lt 2`$. Every inactive corner stays beyond $`\sqrt{9/2}-0.01\gt 2`$. Thus no cutoff switches anywhere in the closed ball. Body-wall clearance is at least $`1.5-0.01-0.2=1.29\gt 0`$.

Write a source Hessian as $`k_o[A(r)zz^T-B(r)I]`$, with $`A=3r/(r^3+\epsilon)^2`$ and $`B=1/(r^3+\epsilon)`$. For a unit direction,

```math
\lVert DH_o\rVert\leq k_o\left[|A'|r^2+2|A|r+|B'|\right]\leq\frac{30k_o}{r^4}.
```

The last inequality follows from $`|A'|\leq21/r^6`$, $`2|A|r\leq6/r^4`$ and $`|B'|\leq3/r^4`$. On this ball, $`r\geq1.49`$. Summing 20 sources gives

```math
L\leq\frac{20\cdot30\cdot0.35}{1.49^4}
\approx42.60633925\lt 43.
```

Hence $`\lVert H(x)-H(x^{*})\rVert\lt 43\rho=0.43`$. Combining this with $`0.79\lt \lambda\lt 1.04`$ yields

```math
0.36I\preceq H(x)\preceq1.47I
```

throughout the ball. Using the current default gain 0.50 in this calculation would describe a different example; it must not be substituted for the saved gain 0.35.

## 4. Invariant energy sublevel and initial membership

Let $`W=U(x)-U(x^{*})+m\lVert v\rVert^2/2`$. Choose $`c=1.2\times10^{-5}`$. The position boundary requires

```math
W\geq\frac{0.36}{2}(0.01)^2=1.8\times10^{-5}\gt c.
```

The compact sublevel $`K_c`$ from the general theorem lies strictly inside the smooth collision-free ball. It is positively invariant. Strong convexity excludes another critical point there, and LaSalle gives local asymptotic stability of $`(x^{*},0)`$.

The saved perturbations are

```math
x(0)-x^{*}=(0.003,-0.002),\qquad v(0)=(0.001,-0.0005).
```

Their energy is bounded analytically by

```math
W(0)\leq\frac{1.47}{2}(0.003^2+0.002^2)
+\frac12(0.001^2+0.0005^2)
=1.018\times10^{-5}\lt c.
```

Thus the initial state belongs to the certified sublevel. No random placement is used; the historical parameter record's seed does not determine these explicitly specified initial coordinates.

## 5. Numerical supporting evidence

[The implementation](../Code/theoretical_analysis.py) integrates the unclipped continuous ODE with DOP853 for 20 s, relative tolerance $`10^{-11}`$, absolute tolerance $`10^{-13}`$, maximum internal step 0.02 s and output interval 0.01 s. Quadrature tolerances are $`10^{-12}`$. This is separate from capped semi-implicit Euler exploration.

| Measurement | Saved value |
| --- | ---: |
| Initial relative energy | $`5.8284460336\times10^{-6}`$ |
| Final relative energy | $`1.1102230246\times10^{-16}`$ |
| Largest recorded energy increase | $`4.4408920985\times10^{-16}`$ |
| Maximum trapezoidal energy-balance residual | $`1.6066888986\times10^{-10}`$ |
| Initial / maximum position error | 0.0036055513 / 0.0037587523 units |
| Final position error | $`1.8239484938\times10^{-9}`$ units |
| Final speed | $`4.4149171915\times10^{-10}`$ units/s |
| Minimum sampled body-wall clearance | 1.2968540 units |

All saved sampled states are collision-free, inside the certified ball and retain the active set. Error may initially grow because initial velocity is nonzero. The analytical argument supplies invariance for the exact ODE; sampled checks and floating-point integration do not prove between-sample behavior by themselves.

Figures: [energy](../Results/theoretical_validation/energy_vs_time.png), [speed](../Results/theoretical_validation/speed_vs_time.png), [equilibrium error](../Results/theoretical_validation/distance_to_equilibrium.png), [recovery](../Results/theoretical_validation/perturbation_recovery.png).

Reproduce into a new destination:

```sh
python Code/theoretical_analysis.py --output Results/theoretical_validation_repeat
```

## 6. Why a zero-force point need not be attractive

In the empty 20 × 20 workspace, a neighborhood of $`(10,10)`$ has no wall samples within range 2. There $`F=0`$ and the shifted potential is zero. Every nearby zero-velocity position is an equilibrium.

For a sufficiently small initial velocity that stays in this flat region,

```math
v(t)=v(0)e^{-bt/m},\qquad
x(t)=x(0)+\frac mbv(0)(1-e^{-bt/m}).
```

The robot generally settles at a different point. An arbitrarily selected point in this continuum is not locally attractive. This example explains why a stopped exploration robot is not automatically a certified isolated stable equilibrium. [The tests](../Code/test_theory.py) check two distinct zero-force positions as well as potential derivatives, Hessian derivatives, energy dissipation and numerical recovery.

## Sources and disclosure

The model and techniques are attributed in the [general analysis](General_Theoretical_Analysis.md#6-attribution-and-evidence) and [model development](Mathematical_Model_Development.md#references-and-attribution). Shell calculations, numerical bounds and this particular equilibrium example are project-specific derivations. The earlier analysis and the final two-robot certificate are complementary, not interchangeable.

ChatGPT and OpenAI Codex assisted with generating parts of the simulation code, mathematical derivations, computational verification, figure generation, report editing, repository documentation, identifying and formatting references, and reproducibility testing. Fresh-installation and reproduction testing was conducted against approved commit `3b7f24abca42f9c08c15a215022f3d00950db853` to check the published code and numerical results. See [ChatGPT [15]](../README.md#ref-15) and [Codex [16]](../README.md#ref-16). Generated material was reviewed and checked; disclosure is not itself a statement of course authorization.
