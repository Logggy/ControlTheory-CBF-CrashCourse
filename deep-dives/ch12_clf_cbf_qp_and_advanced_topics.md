# Chapter 12 Deep Dive: CLF-CBF-QP Practice with Feasibility and Sampling Diagnostics

## Why This Chapter Matters

Chapter 12 combines performance and safety constraints in one optimization controller and emphasizes implementation trust diagnostics.
This is where theory and engineering operations meet.

## Acronyms and New Terms (Textbook Definitions)

- **CLF**: Control Lyapunov Function.
- **CBF**: Control Barrier Function.
- **QP**: Quadratic Program.
- **Fallback control**: deterministic alternative action used when primary QP output is unavailable/infeasible.
- **Infeasible step**: time step where constraints cannot be satisfied simultaneously under current model/bounds.

## CLF-CBF-QP Equation Set

$$
\min_{u,\delta} (u-u_{nom})^2 + p\delta^2
$$

subject to

$$
L_fV + L_gV\,u \le -cV + \delta,
$$

$$
L_fh + L_gh\,u + \gamma h \ge 0,
$$

$$
u_{min}\le u\le u_{max}.
$$

Role of relaxation variable $\delta$:
allows soft CLF violation so solver can remain feasible when strict performance and strict safety conflict.

## Continuous-Time Theory vs Sampled Implementation

CLF/CBF inequalities are continuous-time statements.
In sampled control with period $\Delta t$, coarser sampling can alter effective behavior and margin observations.
Therefore sample-time sweeps are part of safety interpretation, not optional extras.

## Why Feasibility and Fallback Must Be Logged

The effective deployed controller is

- QP output when feasible,
- fallback policy otherwise.

If fallback frequency is high, the implemented policy differs materially from intended CLF-CBF-QP design.

## What the Notebook Demonstrates

Across multiple $\Delta t$ values, it logs:

- trajectories,
- minimum barrier margins,
- infeasible-step counts,
- fallback-step counts,
- warning thresholds.

This creates a deployment-oriented diagnostic map.

## How to Read the Figures

### Figure 1: Trajectory Comparison Across Sample Periods

Behavioral view of discretization effects on near-boundary motion.

### Figure 2: Margin and Diagnostic Burden

Left panel: margin quality.
Right panel: implementation burden (fallback/infeasible counts).

Both are required for trustworthy interpretation.

## Common Misreadings to Avoid

1. "Trajectory looks safe, so design is reliable."
Not if fallback dominates operation.

2. "Infeasible counts are solver details."
They are control-design diagnostics and should drive redesign/tuning.

3. "Continuous-time guarantees transfer unchanged to large dt."
Not generally true; sampling can materially change observed behavior.

## Final Course Synthesis

With this chapter, the full pathway is complete:

- nominal feedback design,
- observer-based estimation,
- constrained optimization filtering,
- barrier-set invariance reasoning,
- control-affine CBF derivation,
- practical safety filtering,
- CLF-CBF-QP deployment diagnostics.

This is the lecture-ready conceptual arc for rigorous CBF discussions.
