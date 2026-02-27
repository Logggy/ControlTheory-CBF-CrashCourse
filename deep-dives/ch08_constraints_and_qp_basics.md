# Chapter 8 Deep Dive: Quadratic Program (QP) Foundations for Constrained Control

## Why This Chapter Matters

Constrained control is the point where nominal feedback laws meet physical and safety limits.
Quadratic programming is the standard mechanism for resolving these conflicts while preserving nominal behavior as much as possible.

## Acronyms and New Terms (Textbook Definitions)

- **QP**: Quadratic Program.
Optimization problem with quadratic objective and linear constraints.

- **CLF**: Control Lyapunov Function.
A function used to encode performance/stability decrease conditions.

- **CBF**: Control Barrier Function.
A function used to encode safety-set invariance conditions.

- **KKT conditions**: Karush-Kuhn-Tucker conditions.
Necessary optimality conditions for constrained optimization under regularity assumptions.

## Canonical CLF-CBF-QP Structure

$$
\min_{u,\delta} (u-u_{nom})^2 + p\delta^2
$$

subject to

$$
L_fV + L_gV\,u \le -cV + \delta,
$$

$$
L_fh + L_gh\,u + \alpha(h) \ge 0,
$$

$$
u_{min} \le u \le u_{max}.
$$

Interpretive meaning of terms:

- $(u-u_{nom})^2$: keep command close to nominal action,
- $p\delta^2$: penalize CLF relaxation,
- CLF inequality: enforce performance trend,
- CBF inequality: enforce safety trend,
- bounds: enforce actuator feasibility.

## Feasibility and Fallback as First-Class Behavior

A constrained controller should be interpreted as a hybrid policy:

1. optimization mode (QP feasible),
2. fallback mode (infeasible/unavailable solver output).

Therefore diagnostic fields (status, fallback flags) are part of controller behavior, not secondary logs.

## What the Notebook Shows

The notebook sweeps state values and records full solver output channels.
This allows direct interpretation of where constraints activate and how often fallback logic is used.

## How to Read the Figures

### Figure 1: Nominal vs Filtered Control

Look for regions where filtered control deviates from nominal.
Those regions correspond to active constraints.

### Figure 2: Status Count Summary

Counts of feasible/fallback/status categories quantify operating-mode burden.
High fallback fraction indicates optimization policy is not governing behavior most of the time.

## Common Misreadings to Avoid

1. "Smooth filtered control means the design is healthy."
False without feasibility/status confirmation.

2. "Objective value is enough for evaluation."
False; constraints and feasibility are primary in safety-critical settings.

3. "Fallback in this sweep is harmless."
Not necessarily; fallback frequency can indicate structural tuning/model issues.

## Bridge to Chapter 9

Chapter 9 applies this constrained-control mindset to explicit safe-set invariance using CBF conditions.
