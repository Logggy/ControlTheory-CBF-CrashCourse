# Chapter 4 Deep Dive: PID Error Handling Under Saturation and Integral Memory Effects

## Why This Chapter Exists

PID is often taught as a formula and tuned heuristically.
This chapter instead treats PID as an error-handling mechanism inside a constrained actuator loop.

The core claims are:

- tracking quality is fundamentally an **error-dynamics** question,
- integral memory is powerful for bias rejection but can create windup when limits are active,
- saturation changes the closed-loop dynamics and must be analyzed explicitly.

## The Central Signal Is Error, Not State Alone

With constant reference $x_{ref}$, define

$$
e(t)=x(t)-x_{ref}.
$$

For plant

$$
\dot{x}=a x + b u_{sat} + d_{bias},
$$

error dynamics become

$$
\dot{e}=a e + (a x_{ref}+d_{bias}) + b u_{sat}.
$$

This form isolates the control problem clearly:

- the term $(a x_{ref}+d_{bias})$ is a constant bias load,
- control must create a balancing action through $u_{sat}$.

## P-Only Handling: Fast Reaction, Limited Bias Rejection

For P-only command $u=-k_p e$ (ignoring saturation for theory check),

$$
\dot{e}=(a-bk_p)e + (a x_{ref}+d_{bias}).
$$

Steady-state error is

$$
e_{ss}^{(P)}=-\frac{a x_{ref}+d_{bias}}{a-bk_p}.
$$

So under constant bias, P-only generally yields nonzero offset even if stable.
That is not a tuning accident; it is structural for this disturbance model.

## PI Handling: Error Memory for Bias Cancellation

PI command is

$$
u = -k_p e - k_i I,
\qquad \dot{I}=e.
$$

Ignoring saturation, equilibrium satisfies

$$
\dot{e}=0,\ \dot{I}=0 \Rightarrow e^*=0,
\qquad I^*=\frac{a x_{ref}+d_{bias}}{b k_i}.
$$

Interpretation:
- proportional term handles immediate mismatch,
- integral term adapts bias-canceling offset over time.

That is why PI is the standard next step after P when constant bias is present.

## Saturation as a Dynamics Modifier

Actuator limits enforce

$$
u_{sat}=\mathrm{clip}(u,u_{min},u_{max}).
$$

Define saturation residual

$$
r_{sat}=u_{sat}-u.
$$

Then error dynamics can be written as

$$
\dot{e}=a e + (a x_{ref}+d_{bias}) + b u + b r_{sat}.
$$

So saturation contributes an additional nonlinear term $b r_{sat}$.
When command is feasible, $r_{sat}=0$.
When clipped, $r_{sat}\neq0$ and effective dynamics differ from nominal controller design.

## Integral Memory and Windup Mechanism

Windup is a mechanism, not just a large integral value.
The sequence is:

1. command reaches actuator limit,
2. integral state continues integrating error in a direction actuator cannot realize,
3. unsaturated command drifts further from feasible region,
4. recovery slows and effort can increase.

This chapter compares:

- `PI_naive`: integral always updates,
- `PI_antiwindup`: integral updates conditionally when saturation is absent or when integration helps restore feasibility.

That conditional rule makes integral memory more "plant-realizable" under limits.

## How to Read Chapter Figures

### Figure 1: Tracking and Signed Error

Figure 1 answers outcome-level questions:

- who reduces steady-state error more,
- how transient error behaves,
- whether anti-windup preserves PI benefit without severe transient penalty.

### Figure 2: Effort + Integral + Saturation Activity

Figure 2 answers mechanism-level questions:

- how often each controller saturates,
- how integral memory grows under each approach,
- whether command burden is concentrated near limits.

### Figure 3: Command Decomposition and Saturation Residual

Figure 3 is the detailed internals view:

- unsaturated command vs applied command,
- separate $u_P$ and $u_I$ contributions,
- saturation residual trajectory,
- integral-memory trajectory compared to ideal unsaturated PI equilibrium reference.

This figure is where windup behavior becomes explicit rather than inferred.

## Why Error Handling Must Be Multi-Metric

A single "best" metric is misleading in constrained control.
This chapter reports:

- steady-state and RMS error,
- RMS control effort,
- saturation fraction,
- saturation residual magnitude,
- maximum integral-memory magnitude.

These jointly capture accuracy, feasibility burden, and windup risk.

## Common Misinterpretations to Avoid

1. "PI always dominates P."
PI can improve offset while worsening transient/effort under saturation if memory is unmanaged.

2. "If final error is small, design is done."
You must also check saturation burden and control effort realism.

3. "Saturation is an implementation detail outside theory."
Saturation changes effective dynamics through $r_{sat}$ and must be part of analysis.

## Bridge to Chapter 5

Chapter 5 formalizes stability claims (Lyapunov and linearization limits).
This chapter prepares that step by making closed-loop mechanisms explicit under non-ideal yet realistic constraints.
