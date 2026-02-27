# Chapter 8 Deep Dive: Quadratic Programming (QP) Foundations for Constrained Control

## Why QP Is Central in Modern Control

Classical feedback laws such as PID and LQR generate a command quickly, but they do not automatically enforce all practical constraints.

Real systems must respect:

- actuator limits,
- safety constraints,
- performance preferences,
- feasibility under conflicting objectives.

A Quadratic Program (QP) is the standard mechanism for reconciling these requirements online.

In safety-critical control, this chapter is foundational because CLF-CBF controllers are almost always implemented as QPs.

## Learning Goals

1. Define a QP mathematically and identify why it is convex under standard conditions.
2. Convert CLF-CBF constraints into linear inequalities in decision variables.
3. Explain the objective terms and what each one represents physically.
4. Explain feasibility, active constraints, and fallback behavior.
5. Understand why solver diagnostics are part of controller behavior.

## Formal QP Definition

A standard convex QP is:

$$
\begin{aligned}
\min_{z \in \mathbb{R}^p} \quad & \frac{1}{2} z^T H z + f^T z \\
\text{s.t.} \quad & G z \le q, \\
& A_{eq} z = b_{eq},
\end{aligned}
$$

with $H \succeq 0$.

Why convexity matters:

- any local optimum is global,
- numerical solvers are reliable under proper scaling/conditioning,
- solution sensitivity is easier to interpret.

## CLF-CBF-QP in This Course: Decision Variables and Constraints

Typical decision vector:

$$
z = \begin{bmatrix} u \\ \delta \end{bmatrix},
$$

where:

- $u$ is control input,
- $\delta \ge 0$ is CLF relaxation slack.

Objective:

$$
\min_{u,\delta} \; (u-u_{nom})^2 + p\,\delta^2.
$$

Constraint set:

$$
L_fV + L_gV\,u \le -cV + \delta,
$$

$$
L_fh + L_gh\,u + \alpha(h) \ge 0,
$$

$$
u_{min} \le u \le u_{max}, \qquad \delta \ge 0.
$$

Interpretation:

- first term keeps behavior near nominal controller,
- second term discourages unnecessary CLF violation,
- CLF inequality is performance-oriented and softened by $\delta$,
- CBF inequality is safety-oriented and usually kept hard,
- actuator bounds encode hardware feasibility.

## Acronyms and Full Terms

- **QP**: Quadratic Program.
- **CLF**: Control Lyapunov Function.
- **CBF**: Control Barrier Function.
- **KKT**: Karush-Kuhn-Tucker optimality conditions.
- **OSQP**: Operator Splitting Quadratic Program solver (commonly ADMM-based for sparse QPs).

## KKT Conditions: Why They Matter Conceptually

For convex QPs with regularity conditions, the solution satisfies KKT equations combining:

1. primal feasibility,
2. dual feasibility,
3. complementarity,
4. stationarity of Lagrangian gradient.

You do not need to solve KKT equations manually for each step, but KKT explains two important control facts:

- "active" constraints are the ones shaping the final command,
- the filtered command changes regime as active sets change.

This is why filtered input curves can have slope changes when different constraints become active.

## Feasibility Is a First-Class Design Object

A controller implemented by QP is actually a hybrid policy:

1. If feasible and solved: apply optimizer output.
2. If infeasible or solver fails: apply deterministic fallback.

Therefore fields like `status`, `feasible`, and `fallback_used` are part of the control law itself, not optional logs.

Common reasons for infeasibility:

- CBF condition conflicts with input limits,
- CLF and CBF demands conflict with each other and available authority,
- poor scaling or pathological numerical settings.

## Mapping to Notebook Workflow

Step-by-step notebook logic:

1. Sweep state values over a design range.
2. Build CLF and CBF terms at each state.
3. Solve the QP (or deterministic fallback path).
4. Log control, status, and bound adherence.
5. Visualize nominal-vs-filtered commands and status counts.

This sweep converts theory into a geometry question: where in state space does optimization intervene?

## How to Interpret the Figures

### Figure 1: Nominal vs Filtered Control

This figure reveals where constraints matter.

- overlap region: nominal policy already admissible,
- gap region: optimization modifies command to enforce constraints.

If the filtered command repeatedly lands on bounds, the design may be actuator-limited.

### Figure 2: Status Count Diagnostic

This figure shows operational mode distribution.

Use it to answer:

- how often is optimizer in nominal feasible mode,
- how often does fallback dominate,
- whether constraint design is realistic for the operating range.

A high fallback fraction is a design warning even if trajectories "look fine" in one simulation.

## Common Misinterpretations

1. "QP is just a solver trick."
No. It is the formal mechanism that encodes and reconciles control objectives.

2. "If objective value is low, system is good."
No. Safety/feasibility constraints are primary in safety-critical control.

3. "Infeasibility is a rare edge case."
No. In constrained control it is expected and must be engineered explicitly.

## Bridge to CBF Chapters

This chapter provides the optimization backbone used in Chapters 10-12.
Once CBF inequalities are derived, they become linear constraints in $u$ for control-affine systems, which is exactly what makes real-time CLF-CBF-QP implementation practical.
