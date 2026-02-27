# Chapter 12 Deep Dive: CLF-CBF-QP, Feasibility Management, and Advanced CBF Practice

## Why This Final Chapter Is Critical

Chapter 12 combines the full stack:

- nominal control objective,
- safety invariance objective,
- constrained optimization implementation,
- infeasibility/fallback handling,
- sampled-data diagnostics.

This is the practical form used in many modern safety-critical controllers.

## Learning Goals

1. Write and interpret the full CLF-CBF-QP optimization problem.
2. Explain why CLF is often softened and CBF kept hard.
3. Understand infeasibility and fallback as part of the implemented policy.
4. Analyze sample-time sensitivity and why continuous-time guarantees can degrade.
5. Identify advanced extensions: HOCBF, robust margins, discrete-time caveats.

## Full CLF-CBF-QP Formulation

Decision variables:

$$
(u,\delta), \quad \delta \ge 0.
$$

Objective:

$$
\min_{u,\delta} (u-u_{nom})^2 + p_{relax}\,\delta^2.
$$

Constraints:

$$
L_fV(x) + L_gV(x)u \le -c_{clf}V(x) + \delta,
$$

$$
L_fh(x) + L_gh(x)u + \alpha(h(x)) \ge 0,
$$

$$
u_{min} \le u \le u_{max}, \quad \delta \ge 0.
$$

With $\alpha(h)=\gamma h$, CBF inequality becomes linear in $(u)$ and CLF inequality linear in $(u,\delta)$.

## What Each Piece Means Physically

- $u_{nom}$: desired performance action from nominal controller.
- $(u-u_{nom})^2$: minimal intervention principle.
- CLF inequality: encourages progress toward performance target.
- $\delta$: allows temporary performance relaxation when strict progress conflicts with safety.
- CBF inequality: enforces safety-set invariance condition.
- input bounds: enforce hardware realism.

In many safety designs, CBF is hard and CLF is soft because safety is non-negotiable while performance can be relaxed.

## Feasibility: The Most Important Implementation Reality

Even with soft CLF, QP may still be infeasible because:

- CBF and actuator bounds conflict,
- model mismatch shifts true dynamics,
- relative-degree assumptions are violated,
- numerical conditioning degrades solve reliability.

Therefore, deployed controller must define deterministic fallback policy.

Implemented policy is:

1. if QP optimal: apply optimizer output,
2. otherwise: apply known fallback (for example projected/saturated nominal),
3. log status and fallback flags at every step.

If fallback dominates, you are not truly running CLF-CBF-QP most of the time.

## Sampled-Data Effects and Discretization Caveat

Most CLF/CBF inequalities are derived in continuous time.
In implementation, control is updated every $\Delta t$ and held between updates.

Consequences of larger $\Delta t$:

- between-sample evolution can erode safety margin,
- corrective action arrives later,
- effective closed-loop behavior can differ from continuous-time ideal.

So sample-time sweeps are required for credible safety claims.

## Advanced Topics You Should Know by Name

### High-Order CBF (HOCBF)

Needed when relative degree of barrier is greater than one.
Build recursive constraints until input appears.

### Robust CBF

Accounts for disturbance/model uncertainty by tightening constraints or adding robustness margins (for example subtracting uncertainty bound terms).

### Exponential CBF Variants

Use structured multi-parameter class-$\mathcal{K}$ style shaping for higher-order dynamics.

### Discrete-Time CBF Interpretations

Discrete invariance conditions are not identical to continuous-time ZCBF conditions; careful formulation is needed for high-fidelity sampled systems.

## How to Read the Notebook Figures

### Figure 1: Trajectories Across $\Delta t$

Interpretive question:

- how does coarse sampling alter near-boundary behavior and transient quality?

If larger $\Delta t$ shows smaller margins or more excursions, that is expected sampled-data degradation.

### Figure 2: Margin and Diagnostic Burden

Use both panels together:

- margin panel says how close to unsafe region you run,
- diagnostic panel says how often infeasible/fallback events occur.

Both are required for deployment readiness.

## Common Misreadings

1. "Safe-looking trajectory means robust controller."
False if fallback is frequent or assumptions are violated.

2. "Infeasible flags are solver details."
False. They are controller behavior diagnostics.

3. "Continuous-time proof transfers automatically to any sample time."
False. Sampling can materially change realized margins.

## Final Course Synthesis

The complete CBF pathway now reads:

1. model dynamics and assumptions,
2. design nominal controller (PID/state feedback/LQR),
3. establish estimation layer when full state unavailable,
4. define safety set $\mathcal{C}$ via $h(x)$,
5. derive CBF inequality through Lie derivatives,
6. enforce CLF/CBF/bounds through QP,
7. monitor feasibility and fallback in deployment,
8. validate sampled-data and uncertainty sensitivity.

This is the lecture-ready conceptual and implementation arc for modern CBF-based control.
