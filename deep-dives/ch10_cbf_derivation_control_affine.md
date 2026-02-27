# Chapter 10 Deep Dive: CBF Derivation for Control-Affine Systems, Lie Derivatives, and Relative Degree

## Why This Chapter Exists

Chapter 9 introduced safety sets conceptually.
Chapter 10 provides the formal machinery used in modern nonlinear control papers and implementations:

- control-affine dynamics,
- Lie derivatives,
- CBF inequality construction,
- relative-degree diagnostics,
- feasibility geometry.

Without this chapter, CBF design becomes pattern-matching. With this chapter, you can derive constraints correctly for new systems.

## Learning Goals

1. Write safety constraints for control-affine systems from first principles.
2. Compute $L_f h$ and $L_g h$ and interpret their physical meaning.
3. Explain why first-order CBF requires input to appear in first derivative of barrier.
4. Diagnose relative-degree mismatch and motivate High-Order CBF (HOCBF) methods.
5. Convert CBF inequality into admissible control intervals under bounds.

## Control-Affine Model and Safety Function

Assume dynamics:

$$
\dot{x} = f(x) + g(x)u,
$$

with scalar input $u$ for this chapter's examples.

Define safety function $h(x)$ and safe set:

$$
\mathcal{C} = \{x : h(x) \ge 0\}.
$$

Differentiate $h$ along trajectories:

$$
\dot{h}(x,u) = \nabla h(x)^T \dot{x}
= \nabla h(x)^T f(x) + \nabla h(x)^T g(x) u.
$$

Define Lie derivatives:

$$
L_f h(x) = \nabla h(x)^T f(x),
\qquad
L_g h(x) = \nabla h(x)^T g(x).
$$

So

$$
\dot{h}(x,u) = L_f h(x) + L_g h(x)u.
$$

## CBF Inequality (Zeroing Form)

Choose class-$\mathcal{K}$ function $\alpha$, often $\alpha(h)=\gamma h$.
Enforce

$$
L_f h(x) + L_g h(x)u + \alpha(h(x)) \ge 0.
$$

With linear $\alpha$:

$$
L_f h(x) + L_g h(x)u + \gamma h(x) \ge 0.
$$

This is affine in $u$, which is why it fits naturally inside QP constraints.

## Physical Meaning of Each Term

- $L_f h$: how safety margin evolves under natural drift if you apply no control.
- $L_g h\,u$: how control can change safety margin at that state.
- $\alpha(h)$: margin-dependent correction shaping how strongly boundary is protected.

This decomposition is operational: if $L_g h$ is tiny, you have little direct authority to modify $\dot{h}$ with $u$.

## Relative Degree: Structural Requirement

Relative degree of $h$ w.r.t. input is the number of derivatives needed before $u$ appears explicitly.

First-order CBF requires relative degree 1, i.e., $L_g h \neq 0$ on the operating set.

If $L_g h = 0$ in relevant states, first derivative of $h$ does not depend on $u$. Then first-order CBF cannot enforce safety directly.

This is not a tuning issue. It is structural.

## HOCBF Motivation (When Relative Degree > 1)

For higher relative degree, one builds recursive constraints on a sequence:

$$
\psi_0(x)=h(x),
$$

$$
\psi_1(x)=\dot{\psi}_0 + \alpha_1(\psi_0),
$$

$$
\psi_2(x)=\dot{\psi}_1 + \alpha_2(\psi_1), \; \ldots
$$

until control appears. Then impose final inequality on highest-order $\psi_r$.

This is the High-Order CBF (HOCBF) idea.

## Feasible Input Interval Geometry (Scalar Input)

For one input, CBF inequality and actuator bounds define an interval.
From

$$
L_f h + L_g h u + \gamma h \ge 0,
$$

solve for admissible $u$.

If $L_g h > 0$:

$$
u \ge -\frac{L_f h + \gamma h}{L_g h}.
$$

If $L_g h < 0$:

$$
u \le -\frac{L_f h + \gamma h}{L_g h}.
$$

Intersect with $[u_{min},u_{max}]$.
If lower bound exceeds upper bound, constraints are infeasible at that state.

This geometric view explains many solver statuses without ambiguity.

## How to Read Notebook Figures

### Figure 1: $L_g h$ Profiles

This is the direct control-authority diagnostic.
Where $L_g h$ approaches zero, first-order CBF leverage disappears.

Interpretive question:

- is low $L_g h$ local and avoidable, or does it dominate the operating region?

### Figure 2: Feasible Interval Plot

Shows lower and upper admissible control induced by CBF plus bounds.
Shaded feasible region indicates states where a safe admissible control exists.

Interpretive question:

- are infeasible regions caused by weak control authority, adverse drift, tight bounds, or all three?

## Common Mistakes

1. Sign error in $h$ definition.
If safe set and inequality sign are inconsistent, filter may enforce unsafe behavior.

2. Treating $L_g h=0$ as solver issue.
This is a model-structure issue requiring HOCBF or barrier redesign.

3. Ignoring actuator bounds in derivation.
Safety claims are invalid if bounds are omitted but present in deployment.

## Bridge to Chapter 11

Chapter 11 uses this derivation to build a practical safety filter around a nominal controller and explores how $\gamma$ tuning changes safety margin and tracking error.
