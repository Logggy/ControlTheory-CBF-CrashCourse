# Chapter 11 Deep Dive: Implementing a CBF Safety Filter Around a Nominal Controller

## Why This Chapter Matters

This chapter is where CBF theory becomes a deployable architecture:

1. design nominal controller for performance,
2. apply safety filter to enforce invariance,
3. quantify tradeoff between safety margin and nominal tracking.

That architecture is common in robotics and safety-critical control because it preserves existing nominal controllers while adding a mathematically explicit safety layer.

## Learning Goals

1. Explain the nominal-plus-filter architecture precisely.
2. Understand the scalar analytic filter used in this chapter.
3. Interpret the role of barrier gain $\gamma$.
4. Read safety-margin vs tracking-error tradeoff plots for tuning.
5. Identify failure modes and diagnostic checks needed before deployment.

## Core Architecture and Notation

Nominal policy:

$$
u_{nom} = \pi_{nom}(x, x_{ref}, \ldots).
$$

Safety filter output:

$$
u_{safe} = \Pi_{\mathcal{U}_{safe}(x)}(u_{nom}),
$$

where $\Pi$ is projection/clipping onto state-dependent admissible control set.

For the 1D chapter model with $\dot{x}=u$ and $h(x)=x$:

$$
\dot{h} + \gamma h = u + \gamma x \ge 0
\;\Rightarrow\;

u \ge -\gamma x.
$$

With actuator bounds, admissible interval is:

$$
\mathcal{U}_{safe}(x)=\{u: \max(u_{min},-\gamma x) \le u \le u_{max}\}.
$$

Filtered control is therefore a clipped nominal action in this interval.

## Why $\gamma$ Matters

$\gamma$ sets barrier response aggressiveness:

- larger $\gamma$ usually pushes state away from boundary faster,
- but can increase deviation from nominal behavior,
- can also increase control magnitude demand and potential saturation activity.

So $\gamma$ is a policy-shaping parameter, not a cosmetic constant.

## Safety vs Performance Tradeoff

When nominal action conflicts with safety:

- filter prioritizes safety constraint,
- performance objective (tracking) is sacrificed as needed.

This is expected and desirable in safety-critical design.
The goal is not zero tracking error at all costs; the goal is best feasible performance subject to safety.

## Notebook Workflow: What Is Being Measured

The notebook runs:

- one nominal baseline,
- multiple filtered runs across $\gamma$ values.

It logs and compares:

- state trajectories,
- control trajectories,
- minimum barrier margin $\min_t h(x(t))$,
- RMS tracking error,
- saved artifacts for reproducibility.

This gives both qualitative and quantitative tuning evidence.

## How to Read the Figures

### Figure 1: Trajectories Across $\gamma$

Primary interpretation:

- does each filtered trajectory avoid boundary crossing,
- how far from boundary each gain keeps the state,
- how conservative each gain appears relative to nominal motion.

### Figure 2: Margin-Error Tradeoff Map

This is the tuning figure.
Each point corresponds to one controller setting.

- one axis: safety margin metric,
- second axis: tracking error metric.

Use it to choose gains that satisfy minimum safety margin while preserving acceptable performance.

## Design and Deployment Checks

Before trusting a tuned filter, check:

1. Near-boundary initial conditions ($h(x_0)\approx 0$).
2. Aggressive reference commands that challenge safety.
3. Actuator saturation frequency.
4. Sensitivity to sampling period and model mismatch.
5. Deterministic fallback behavior for infeasible states.

## Common Misreadings

1. "Largest $\gamma$ is always safest and best."
Not always; it may overconstrain behavior and inflate effort.

2. "If one simulation stayed safe, design is done."
No; need stress and robustness sweeps.

3. "Any tracking loss means filter is wrong."
No; tracking loss in conflict regions is expected safety-priority behavior.

## Bridge to Chapter 12

Chapter 12 generalizes from analytic scalar filter to full CLF-CBF-QP implementation with:

- soft CLF via relaxation,
- hard CBF safety constraints,
- infeasibility diagnostics,
- fallback accounting,
- sample-time sensitivity analysis.
