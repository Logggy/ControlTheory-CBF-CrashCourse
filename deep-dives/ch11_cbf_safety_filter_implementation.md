# Chapter 11 Deep Dive: CBF Safety Filter Implementation and Gain Tuning

## Why This Chapter Matters

This chapter implements the operational CBF pattern:

1. nominal controller generates performance command,
2. safety filter modifies command only when required,
3. gain tuning balances safety margin against tracking performance.

## Acronyms and New Terms (Textbook Definitions)

- **CBF**: Control Barrier Function.
- **RMS**: Root Mean Square.
- **Safety filter**: map $u_{nom}\mapsto u_{safe}$ that enforces safety constraints.

## Safety-Filter Architecture in Equations

Conceptual filtered control law:

$$
u_{safe}=\Pi_{\mathcal{U}_{safe}(x)}(u_{nom}),
$$

where $\Pi$ is projection onto safe admissible-input set defined by CBF and bounds.

In the chapter's scalar setup, this projection reduces to an analytic clamp/max-style expression.

## Role of Barrier Gain $\gamma$

$\gamma$ sets how strongly the inequality reacts to barrier margin.
Larger $\gamma$ often pushes trajectories away from boundary faster (more conservative behavior),
but can increase deviation from nominal tracking intent.

## What the Notebook Demonstrates

One nominal baseline and multiple filtered cases are run with different $\gamma$ values.
Outputs include:

- trajectory overlays against boundary,
- minimum safety margins,
- RMS tracking errors,
- tradeoff curve across gains.

## How to Read the Figures

### Figure 1: Trajectories Across Gamma

Shows invariance behavior and qualitative conservatism changes as gain increases.

### Figure 2: Margin vs Tracking Tradeoff

Maps gain to two axes:

- minimum barrier margin,
- RMS tracking error.

This is the formal tuning map for chapter decisions.

## Common Misreadings to Avoid

1. "Largest gamma is always best."
False; excessive conservatism can violate performance requirements.

2. "Filtering should preserve nominal tracking."
False in conflict regions where safety has priority.

3. "Single gain sweep finalizes design."
False; robust tuning requires disturbance/noise/model-mismatch sweeps.

## Bridge to Chapter 12

Chapter 12 adds CLF constraints, infeasibility handling, fallback diagnostics, and sample-time sensitivity for full CLF-CBF-QP practice.
