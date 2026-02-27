# Chapter 10 Deep Dive: Control-Affine CBF Derivation and Relative Degree

## Why This Chapter Matters

To apply CBFs beyond scalar toy examples, we need a general control-affine derivation with Lie derivatives.
This chapter provides that formal machinery and connects barrier choice to input authority.

## Acronyms and New Terms (Textbook Definitions)

- **CBF**: Control Barrier Function.
- **HOCBF**: High-Order Control Barrier Function.
- **Lie derivative**: directional derivative of a function along a vector field.
- **Relative degree**: number of derivatives of output/barrier needed before input appears explicitly.

## Control-Affine Form and Lie Derivatives

System model:

$$
\dot{x}=f(x)+g(x)u.
$$

Barrier derivatives:

$$
L_fh = \nabla h^T f,
\qquad
L_gh = \nabla h^T g.
$$

With $\alpha(h)=\gamma h$, first-order CBF inequality is

$$
L_fh + L_gh u + \gamma h \ge 0.
$$

## Relative-Degree Condition and Structural Limits

If $L_gh=0$ on relevant states, input does not appear in first derivative of barrier.
Therefore first-order CBF cannot directly enforce barrier evolution through $u$.
This is a structural property and motivates HOCBF formulations.

## From Inequality to Feasible Input Interval

For scalar input with bounds $u\in[u_{min},u_{max}]$,
CBF inequality induces a feasible interval that depends on $L_fh$, $L_gh$, and $h$.
When lower bound exceeds upper bound, CBF plus bounds are infeasible at that state.

## What the Notebook Demonstrates

The notebook compares two barrier candidates and computes Lie derivatives on a grid, then converts those into feasible-input intervals.
This links symbolic derivation to control-design geometry.

## How to Read the Figures

### Figure 1: $L_gh$ Profiles

This is the direct first-order control-authority diagnostic.
Near-zero curves indicate relative-degree limitations for first-order CBF enforcement.

### Figure 2: Feasible Input Interval

Shows lower/upper admissible control bounds induced by CBF and actuator limits.
Shaded region is where safe admissible control exists.

## Common Misreadings to Avoid

1. "QP tuning can fix zero $L_gh$."
False; relative-degree mismatch is structural.

2. "Infeasible interval means solver bug."
Not necessarily; it can reflect genuine control-authority limits.

3. "$L_gh\neq0$ at one point is enough."
No; feasibility must hold over the operating set.

## Bridge to Chapter 11

Chapter 11 turns this derivation into a full safety-filter implementation with gain-based tradeoff analysis.
