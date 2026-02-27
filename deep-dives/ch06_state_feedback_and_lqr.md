# Chapter 6 Deep Dive: State Feedback, Pole Geometry, and Linear Quadratic Regulator (LQR)

## Why This Chapter Is a Major Turning Point

Chapters 1-5 built modeling and stability language. Chapter 6 is where we start making real design decisions:

- how aggressively we regulate state,
- how much actuator effort we spend,
- how to reason about tradeoffs in a principled way.

This chapter is directly relevant to Control Barrier Functions (CBFs) because a CBF safety filter is not a full controller by itself. In most practical designs, the CBF layer modifies a nominal controller such as state feedback or LQR. If the nominal layer is poorly designed, the safety filter has to intervene more often and performance degrades.

## Learning Goals

By the end of this chapter, a first-time learner should be able to:

1. Explain what full-state feedback means and why it changes closed-loop eigenvalues.
2. Distinguish controllability, stabilizability, and practical stabilizability concerns under input limits.
3. Write the infinite-horizon continuous-time LQR problem in formal notation.
4. Explain where the Riccati equation appears and what its solution means.
5. Interpret $Q$ and $R$ weighting choices in terms of transient response and actuator burden.
6. Read time-domain, phase-plane, pole, and cost plots as one coherent story.

## Formal Notation and Symbols Used in This Chapter

System model:

$$
\dot{x}(t) = A x(t) + B u(t), \quad x(t) \in \mathbb{R}^n, \; u(t) \in \mathbb{R}^m.
$$

State feedback law:

$$
u(t) = -K x(t), \quad K \in \mathbb{R}^{m \times n}.
$$

Closed-loop matrix:

$$
A_{cl} = A - BK.
$$

LQR cost:

$$
J = \int_0^{\infty} \left(x(t)^T Q x(t) + u(t)^T R u(t)\right) dt,
$$

with $Q \succeq 0$, $R \succ 0$.

Continuous-time Algebraic Riccati Equation (CARE):

$$
A^T P + P A - P B R^{-1} B^T P + Q = 0.
$$

Optimal gain:

$$
K = R^{-1} B^T P.
$$

## The Double Integrator Background and Why It Is Used So Often

The notebook uses the double integrator, typically written as:

$$
\dot{x}_1 = x_2, \quad \dot{x}_2 = u,
$$

or in matrix form:

$$
\dot{x} = \begin{bmatrix}0 & 1 \\ 0 & 0\end{bmatrix}x + \begin{bmatrix}0 \\ 1\end{bmatrix}u.
$$

Interpretation:

- $x_1$ is position,
- $x_2$ is velocity,
- $u$ is acceleration command.

Why this model is central in control education:

1. It is simple enough to derive by hand.
2. It captures core design tension: fast position correction often needs large acceleration.
3. It appears as a local model in robotics, vehicle lateral control, and trajectory tracking.
4. It is controllable but has open-loop poles at the origin, so feedback is necessary for practical regulation.

## State Feedback Theory: What Is Actually Being Designed

With $u=-Kx$, the closed-loop dynamics become:

$$
\dot{x} = (A-BK)x.
$$

This means gain design is matrix design. You do not directly "design a trajectory"; you choose $K$, which sets $A_{cl}$, which sets mode shapes and rates through eigenstructure.

If $\lambda_i(A_{cl})$ have negative real parts (continuous-time), the linear closed loop is asymptotically stable.

### Controllability Prerequisite

Exact pole placement requires controllability of $(A,B)$.

For single-input systems, this is often checked by:

$$
\mathcal{C} = [B\; AB\; A^2B\; \ldots\; A^{n-1}B], \quad \mathrm{rank}(\mathcal{C}) = n.
$$

If a mode is uncontrollable, state feedback cannot move that mode. This is why Chapter 3 is directly relevant to CBF workflows: if the plant cannot be steered in key directions, safety constraints can become infeasible.

## Pole Placement vs LQR: Two Design Philosophies

Pole placement asks: "Where should the closed-loop poles be?"

LQR asks: "What policy minimizes a quadratic measure of state error and control effort?"

These are related but not identical:

- Pole placement gives direct spectral targets but not explicit effort tradeoff.
- LQR encodes tradeoff through $Q$ and $R$ and returns one optimal gain for that cost.

Practical interpretation:

- Larger state penalties in $Q$ generally push for faster regulation.
- Larger effort penalties in $R$ generally reduce control magnitude.
- Extreme choices can lead to actuator saturation or noise-sensitive behavior.

## Where the Riccati Equation Comes From (Conceptual Derivation)

For infinite-horizon continuous-time LQR, one assumes a quadratic value function:

$$
V(x) = x^T P x.
$$

Applying the Hamilton-Jacobi-Bellman (HJB) condition for optimality and minimizing over $u$ yields:

$$
u^*(x) = -R^{-1}B^TPx,
$$

and consistency of the HJB identity forces $P$ to satisfy CARE.

You do not need to memorize the full HJB derivation to use LQR effectively, but you should know this pipeline:

1. choose cost $Q,R$,
2. solve CARE for $P$,
3. compute $K=R^{-1}B^TP$,
4. test transients and actuator burden.

## How to Read the Notebook Figures as One Story

### Figure 1: Time-Domain Responses and Input Demand

This figure addresses:

- regulation speed,
- overshoot/oscillation tendencies,
- required control magnitude.

Key question: does faster regulation require unrealistic actuator effort?

### Figure 2: Phase Portrait and Pole Map

Left panel (phase portrait) shows geometry of trajectories in $(x_1,x_2)$ space.
Right panel (pole map) shows spectral fingerprints of each gain.

The intended linkage is causal:

- eigenvalues set modal decay/rotation,
- modal content shapes phase trajectories.

### Figure 3: Running and Cumulative Objective Decomposition

This is the quantitative tradeoff figure:

- $x^TQx$ shows state-penalty channel,
- $u^TRu$ shows effort-penalty channel,
- cumulative sums show total burden over the full transient.

Two controllers can look similar in state plots but differ heavily in effort cost. Figure 3 exposes that difference.

## Common Failure Modes and Misinterpretations

1. "If it settles fastest, it is best."
False when input cost or saturation risk is unacceptable.

2. "Pole map is enough."
False. Pole location alone does not reveal control effort limits or saturation frequency.

3. "LQR is automatic and always safe."
False. LQR does not enforce state/input safety constraints. That is exactly why later chapters add QP and CBF layers.

4. "A gain that works in simulation guarantees deployment success."
False without robustness checks, uncertainty analysis, and sample-time sensitivity tests.

## Direct Bridge to CBF Chapters

This chapter gives the nominal control law that later gets safety-filtered:

$$
u_{safe} = \text{Filter}(x, u_{nom}).
$$

If $u_{nom}$ is too aggressive near constraints, the safety filter overrides frequently.
If $u_{nom}$ is too weak, performance is poor even without constraints.

So Chapter 6 is not optional background for CBF work; it is the performance foundation on top of which safety constraints are layered in Chapters 8-12.
