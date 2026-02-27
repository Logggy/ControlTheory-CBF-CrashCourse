# Chapter 3 Deep Dive: Controllability and Observability as Non-Negotiable Design Preconditions

## Why This Chapter Exists

A large fraction of control-design confusion comes from tuning gains before verifying structural feasibility.
This chapter makes a strict claim:

- if a required mode is uncontrollable, state-feedback tuning cannot repair that,
- if a required mode is unobservable, output-only interpretation/estimation cannot reliably recover that mode.

So controllability and observability are not "nice-to-have diagnostics"; they are gatekeeper tests.

## The Structural Questions We Must Answer

For a linear model

$$
\dot{x}=Ax+Bu,\qquad y=Cx,
$$

we ask two distinct structural questions:

1. Can actuation channels move all relevant state directions? (controllability)
2. Do measurement channels reveal all relevant state directions? (observability)

These are independent questions. A system may be controllable but poorly observable, or observable but poorly controllable.

## Formal Tests and Their Meaning

### Kalman Rank Tests

Define

$$
\mathcal{C}=[B,AB,\dots,A^{n-1}B],\qquad
\mathcal{O}=\begin{bmatrix}C\\CA\\\vdots\\CA^{n-1}\end{bmatrix}.
$$

Then

$$
\mathrm{rank}(\mathcal{C})=n \Rightarrow \text{controllable},
\qquad
\mathrm{rank}(\mathcal{O})=n \Rightarrow \text{observable}.
$$

These are system-level checks.

### PBH Mode-Level Tests

For each eigenvalue $\lambda\in\sigma(A)$:

$$
\mathrm{rank}([\lambda I-A\;\;B])=n
$$

checks controllability of that mode, and

$$
\mathrm{rank}\!\left(\begin{bmatrix}\lambda I-A\\C\end{bmatrix}\right)=n
$$

checks observability of that mode.

PBH is useful because it tells you *which* mode is blocked, not only that rank failed.

## System Suite Used in the Notebook

The chapter uses three 2-state systems with intentional contrasts:

1. `double_integrator` (benchmark): full controllability/observability.
2. `uncontrollable_unstable`: one unstable mode not actuated by $B$.
3. `unobservable_mode`: one state direction hidden by $C$.

This design choice is deliberate: each failure mode is visible without algebraic clutter.

## Why Uncontrollable Unstable Modes Are Fatal to Stabilization

In the uncontrollable case, the unstable mode has no actuation pathway.
Even if another mode is well-controlled, the unstable uncontrollable component can dominate long-term behavior.

In Chapter 3 simulation, this appears as $x_1$ growth that follows its natural unstable trend despite feedback acting on $x_2$.
That is the key engineering interpretation: feedback may look active, yet the primary risk mode remains untouched.

## Why Unobservable Modes Create Hidden-State Ambiguity

In the unobservable example, two different initial states can generate nearly identical output trajectories.
So output traces alone can look "consistent" while internal state trajectories are materially different.

This is not a plotting artifact. It is the definition of observability failure.

Practical consequence:
- output-only controller assessment can overstate confidence,
- observer design requires explicit observability verification.

## How to Read Chapter Figures

### Figure 1: Rank and PBH Accessibility Dashboard

Figure 1 has two layers:

1. Kalman-rank bars (system-level pass/fail tendency),
2. PBH accessibility table (mode-level pass/fail per eigenvalue).

Read these before behavioral plots. They are structural preconditions.

### Figure 2: Uncontrollable Mode Demonstration

Figure 2 is dedicated to uncontrollability only.

- Top panel: unstable uncontrollable mode $x_1$ versus actuated mode $x_2$, with unstable-reference overlay.
- Bottom panel: control input activity.

Interpretation:
- input is active, but cannot directly influence $x_1$ because of actuator-channel structure,
- so unstable $x_1$ growth persists.

This isolates one structural message clearly: uncontrollability is an actuation-pathway failure.

### Figure 3: Unobservable Mode Demonstration

Figure 3 is dedicated to unobservability only.

- Top panel: output trajectories from two different initial internal states, including output difference.
- Bottom panel: hidden-state trajectories and hidden-state gap.

Interpretation:
- outputs can overlap while hidden internal states differ materially,
- so output agreement is not sufficient evidence of full-state agreement when observability fails.

This isolates the second structural message clearly: unobservability is a measurement-pathway failure.

## Common Misreadings to Avoid

1. "If one state looks well-regulated, design is valid."
Wrong: blocked modes can still violate core objectives.

2. "Output overlap means states are similar."
Wrong: unobservable directions can differ while output matches.

3. "More aggressive gain can fix rank failures."
Wrong: structural channel limitations are not gain-tuning issues.

## Design Implications You Should Carry Forward

When tests fail, redesign actions are architectural:

- modify actuator placement/pathways,
- modify sensing/output channels,
- reduce model order only if removed modes are irrelevant and justified.

Tuning alone is not a valid remedy for structural failures.

## Bridge to Chapter 4

Once controllability/observability checks pass, feedback design tradeoffs become meaningful.
Chapter 4 builds on this by studying PID behavior under actuator limits and integral-memory effects.
