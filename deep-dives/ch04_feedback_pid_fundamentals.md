# Chapter 4 Deep Dive: PID Error Handling Under Saturation, Integral Memory, and Anti-Windup Logic

## Why This Chapter Matters

PID is often taught as a memorized formula. This chapter reframes PID as a mechanistic error-dynamics design under physical limits.

Core thesis:

- proportional action reacts to present error,
- integral action stores past error to cancel constant bias,
- saturation changes effective dynamics,
- unmanaged integral memory under saturation causes windup,
- anti-windup modifies memory update logic to recover practical behavior.

This chapter is the first explicit constrained-control chapter in the course.

## Learning Goals

By the end of this chapter, you should be able to:

1. Derive error dynamics for P and PI control with constant bias disturbance.
2. Explain why P control has nonzero steady-state error under constant bias.
3. Explain how PI eliminates ideal steady-state error in unsaturated conditions.
4. Define saturation residual and explain its role in modified dynamics.
5. Explain windup mechanism step by step.
6. Interpret anti-windup gating signals and resulting performance tradeoffs.

## Model and Notation

Plant:

$$
\dot{x}=ax+bu_{sat}+d_{bias}.
$$

Tracking error:

$$
e=x-x_{ref}.
$$

Error dynamics:

$$
\dot{e}=ae+(ax_{ref}+d_{bias})+bu_{sat}.
$$

The term

$$
c_{bias}=ax_{ref}+d_{bias}
$$

is the constant load control must balance.

## P Control Theory (Unsaturated Reference Analysis)

Command law:

$$
u=-k_pe.
$$

If actuator is unsaturated so $u_{sat}=u$:

$$
\dot{e}=(a-bk_p)e+c_{bias}.
$$

Steady-state error:

$$
e_{ss}^{(P)}=-\frac{c_{bias}}{a-bk_p}.
$$

Interpretation:
P can reduce error magnitude by gain choice, but cannot generally force zero offset under constant bias unless special cancellation occurs.

## PI Control Theory (Unsaturated Reference Analysis)

Command and memory dynamics:

$$
u=-k_pe-k_iI,\qquad \dot{I}=e.
$$

At equilibrium (unsaturated ideal):

$$
\dot{e}=0,\ \dot{I}=0 \Rightarrow e^*=0,
$$

and

$$
I^*=\frac{c_{bias}}{bk_i}.
$$

Interpretation:
Integral action adapts a constant offset command that cancels constant bias load, enabling zero steady-state error in ideal conditions.

## Saturation as a Dynamics Modifier, Not a Cosmetic Limit

Actuator clipping:

$$
u_{sat}=\mathrm{clip}(u,u_{min},u_{max}).
$$

Define saturation residual:

$$
r_{sat}=u_{sat}-u.
$$

Then error dynamics become:

$$
\dot{e}=ae+c_{bias}+bu+br_{sat}.
$$

The $br_{sat}$ term is the key nonlinearity introduced by actuator limits.

- if command is feasible, $r_{sat}=0$,
- if command is clipped, $r_{sat}\neq0$ and effective closed-loop behavior differs from nominal design equations.

## Windup Mechanism (Step-by-Step)

Windup is a causal sequence:

1. command saturates,
2. integral state continues integrating error as if command were realizable,
3. unsaturated command drifts farther from feasible range,
4. when state re-enters feasible region, recovery is delayed by stored integral excess.

This is why windup can increase overshoot, recovery time, and control burden even if final steady-state error eventually improves.

## Anti-Windup Logic Used in This Chapter

The notebook implements conditional integration:

- integrate always in naive PI,
- in anti-windup PI, integrate only when unsaturated or when integration direction helps bring command back into feasible range.

This turns the integral state from unconditional accumulator into feasibility-aware memory.

## How to Read the Figures

### Figure 1: Tracking, Error, and Cumulative Error Burden

Now includes three channels:

1. state tracking with theoretical P steady-state marker,
2. signed error trajectories,
3. cumulative absolute-error integral (IAE).

Use this to compare not just endpoint accuracy but full-transient error burden.

### Figure 2: Saturation, Integral Memory, and Integrator Gating

Now includes four channels:

1. applied input with actuator limits,
2. integral-memory trajectories,
3. saturation flags,
4. integrator-update enable flags.

This figure directly reveals anti-windup mechanism: where integral memory is intentionally paused.

### Figure 3: Command Decomposition and Residual Dynamics

Decomposes each PI variant into:

- unsaturated command,
- saturated command,
- proportional component,
- integral component,
- saturation-active intervals,
- residual and integral memory traces.

This is the figure to diagnose whether memory growth is physically aligned with actuator feasibility.

## Quantitative Metrics and Why They Are All Needed

The chapter tracks:

- steady-state and RMS error,
- RMS control effort,
- saturation fraction,
- residual magnitude statistics,
- max integral-memory magnitude.

No single metric is sufficient.
A low final error can coexist with excessive saturation burden or large internal memory stress.

## Common Misunderstandings

1. "PI always dominates P."
Not under saturation without memory management.

2. "Saturation is implementation detail outside theory."
False. Saturation changes dynamics through $r_{sat}$.

3. "If anti-windup reduces integral quickly, it must hurt accuracy."
Not necessarily; it can improve recovery and reduce infeasible-command burden.

4. "Final error alone is the correct tuning objective."
Incomplete for constrained systems; transient burden and feasibility behavior must be included.

## Practical Tuning Workflow

1. Tune $k_p$ for basic responsiveness without aggressive saturation.
2. Introduce $k_i$ to reduce offset.
3. Quantify saturation and residual burden.
4. Add anti-windup and compare IAE, saturation fraction, and recovery quality.
5. Re-check command realism and actuator duty-cycle implications.

## Why This Chapter Matters for Later Constrained/Safety Control

Saturation-residual language here is a precursor to later optimization-based constrained control (QP/CBF).
In both cases, desired command and feasible command can differ.

Understanding this mismatch and its dynamics is essential before moving to CLF-CBF-QP filters.

## Verification Checklist

1. Theory table aligns with trajectory tail behavior.
2. P offset appears where predicted by error-dynamics formula.
3. PI reduces offset but can increase saturation burden when naive.
4. Anti-windup gating visibly changes integral update behavior.
5. Residual and saturation metrics support figure-level interpretation.

## Bridge to Chapter 5

With mechanism-level feedback behavior understood, Chapter 5 moves to theorem-level stability language using Lyapunov analysis and explicit limits of local linearization.
