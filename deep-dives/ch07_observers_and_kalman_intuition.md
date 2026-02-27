# Chapter 7 Deep Dive: Observers, Estimation Error Dynamics, and Kalman Filter Intuition

## Why Estimation Is Required in Real Control Systems

In theory exercises, full state $x$ is often assumed known. In real systems, sensors usually provide only part of the state, and measurements include noise.

Typical reality:

- we measure output $y$, not full $x$,
- some state components are hidden,
- measurements are noisy,
- model is imperfect.

Observer theory answers: how do we reconstruct a usable estimate $\hat{x}$ so state-feedback control can still run?

This chapter is directly relevant to CBF practice because many CBF constraints are evaluated on estimated state. Estimation error can therefore affect both safety margin interpretation and feasibility.

## Learning Goals

1. Define observability formally and explain why it is the estimation analog of controllability.
2. Derive Luenberger observer error dynamics.
3. Explain observer pole placement tradeoffs (speed vs noise sensitivity).
4. Understand Kalman filtering as uncertainty-weighted correction.
5. State the separation principle and its practical limits.
6. Connect estimation error to safety-critical control design.

## Core Notation and Models

Continuous-time linear plant with measurement:

$$
\dot{x} = A x + B u + w, \qquad y = Cx + v,
$$

where:

- $w$ is process disturbance/noise,
- $v$ is measurement noise.

Luenberger observer:

$$
\dot{\hat{x}} = A\hat{x} + Bu + L(y - C\hat{x}).
$$

Estimation error:

$$
e = x - \hat{x}.
$$

Idealized deterministic error dynamics (ignoring $w,v$):

$$
\dot{e} = (A-LC)e.
$$

This is the key design equation: choose $L$ to shape eigenvalues of $A-LC$.

## Observability: Formal Requirement

For LTI systems, observability matrix:

$$
\mathcal{O} = \begin{bmatrix} C \\ CA \\ CA^2 \\ \vdots \\ CA^{n-1} \end{bmatrix}.
$$

If $\mathrm{rank}(\mathcal{O}) = n$, the system is observable.

Meaning:

- different initial states produce distinguishable outputs,
- hidden state can be reconstructed from input-output history.

If unobservable modes are unstable, estimation can fail even with a sophisticated observer.

## Luenberger Observer Design Intuition

The correction term is $L(y-C\hat{x})$ where $y-C\hat{x}$ is the innovation (residual).

Interpretation:

- large innovation means prediction and measurement disagree,
- gain $L$ determines how aggressively estimate is corrected.

Tradeoff:

- faster observer poles (more negative real parts) reduce transient estimation error,
- but overly fast poles can amplify measurement noise and cause jitter in control $u=-K\hat{x}$.

This bandwidth tradeoff is one of the most common practical tuning decisions.

## Kalman Filter Intuition: Why It Is Different

Luenberger design typically places poles deterministically.
Kalman filtering uses stochastic assumptions and computes optimal gain (minimum estimation variance for linear-Gaussian models).

Scalar measurement update used in the notebook:

$$
K_f = \frac{P^-}{P^- + R},
$$

$$
x^+ = x^- + K_f(y - x^-),
$$

$$
P^+ = (1-K_f)P^-.
$$

Interpretation:

- large predicted variance $P^-$ means model is uncertain, so measurement gets more weight,
- large measurement variance $R$ means sensor is noisy, so correction is reduced.

This is a quantitative trust-balancing mechanism.

## Separation Principle (And Why You Still Need Caution)

For LTI systems under standard assumptions, estimator and controller can be designed separately:

- choose $K$ for regulation,
- choose $L$ (or Kalman filter) for estimation,
- combine as $u=-K\hat{x}$.

Closed-loop augmented dynamics inherit stability if both design pieces are stable.

Practical caution:

- model mismatch,
- nonlinearities,
- saturations,
- delays,

can break the clean textbook picture.

## How to Read Notebook Figures

### Figure 1: True vs Estimated States

Goal: verify whether estimated trajectories converge toward true trajectories after transient mismatch.

- top panel: position estimate quality,
- bottom panel: velocity estimate quality.

If estimates converge and remain smooth under measurement noise, observer is usable for feedback.

### Figure 2: Error Norm and Kalman Channels

Top panel: $\|x-\hat{x}\|$ should contract for a well-tuned observer.
Bottom panel: Kalman gain/covariance trends explain adaptive correction behavior.

Interpretive rule:

- do not treat gain traces as decoration,
- use them to explain why correction intensity changed.

## Why This Matters for CBFs

CBF constraints are often enforced as inequalities in state space, for example $h(x)\ge 0$.
If control uses $\hat{x}$ but true $x$ differs, safety assessment can be optimistic.

Common mitigation ideas:

1. add safety buffer in barrier function (tightened set),
2. use robust CBF margin terms for estimation uncertainty,
3. monitor residuals and reduce performance aggressiveness when estimator confidence drops.

## Common Misreadings

1. "Observer fast is always better."
False under measurement noise.

2. "Small estimation error in one run proves robustness."
False without disturbance/noise sweep.

3. "Kalman equations are black-box magic."
No; they are explicit uncertainty-weighted fusion equations.

## Bridge to Chapter 8

Chapter 8 introduces Quadratic Programs (QPs), where control constraints are handled by optimization at each step.
From this point onward, many controllers are "compute by solve" rather than "compute by direct gain multiplication."
