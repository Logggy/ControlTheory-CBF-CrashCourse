# Chapter 6 Deep Dive: State Feedback and Linear Quadratic Regulator (LQR) Tradeoffs

## Why This Chapter Matters

Chapter 6 is where controller design becomes a multi-objective optimization problem in practice.
The core issue is not only "can we stabilize?" but also:

- how fast we regulate,
- how much actuator effort we spend,
- whether the required effort is realistic.

This tradeoff language is essential before adding safety filters, because Control Barrier Function (CBF) layers modify nominal controllers rather than replacing the need for nominal design.

## Acronyms and New Terms (Textbook Definitions)

- **LQR**: Linear Quadratic Regulator.
A continuous-time optimal-control method for linear systems that minimizes a quadratic cost.

- **RMS**: Root Mean Square.
A magnitude metric for signals over time, defined by

$$
\mathrm{RMS}(z)=\sqrt{\frac{1}{N}\sum_{k=1}^{N} z_k^2}.
$$

- **CARE**: Continuous-time Algebraic Riccati Equation.
The matrix equation solved in infinite-horizon continuous-time LQR.

- **Pole (eigenvalue)**:
A complex number $\lambda_i$ from $A_{cl}$ that determines exponential mode behavior.

## Core System and Feedback Equations

For linear dynamics

$$
\dot{x}=Ax+Bu,
$$

state feedback

$$
u=-Kx
$$

produces closed-loop model

$$
\dot{x}=(A-BK)x,
\qquad A_{cl}=A-BK.
$$

Gain design is therefore closed-loop matrix shaping.

## LQR Theory (Formal Statement)

Infinite-horizon LQR solves

$$
\min_u J=\int_0^{\infty}\left(x^TQx+u^TRu\right)dt,
\qquad Q\succeq0,\ R\succ0.
$$

Under standard stabilizability/detectability assumptions, the optimal solution is

$$
K=R^{-1}B^TP,
$$

where $P$ solves CARE:

$$
A^TP+PA-PBR^{-1}B^TP+Q=0.
$$

The notebook compares fixed gains but interprets results in exactly this cost-decomposition language.

## What the Notebook Is Demonstrating

The notebook evaluates aggressive and conservative gains on the double integrator.
For each profile it logs:

- state and input trajectories,
- running state cost $x^TQx$,
- running effort cost $u^TRu$,
- cumulative objective channels.

This gives a complete mechanism chain:

1. gains set poles,
2. poles shape transients,
3. transients determine cost and effort burden.

## How to Read the Figures

### Figure 1: Time-Domain Regulation and Effort

Use this figure to answer:

- which gain reduces state error faster,
- what input magnitude is required,
- whether input scale approaches practical limits.

### Figure 2: Phase-Plane Geometry and Pole Map

Left panel gives geometric transient shape in state space.
Right panel gives eigenvalue locations of $A_{cl}$.

Interpretation requirement:
trajectory differences should be explainable from pole structure.

### Figure 3: Running and Cumulative Cost Channels

This figure separates state penalty, effort penalty, and cumulative total objective.
It is the quantitative core of the chapter's tradeoff interpretation.

## Common Misreadings to Avoid

1. "Lower state error always means better controller."
False when effort burden becomes unrealistic.

2. "Pole plot alone decides design quality."
False; effort and cost channels still matter.

3. "One metric is enough to tune gain."
False; practical tuning is multi-objective.

## Bridge to Chapter 7

Chapter 7 introduces estimation.
In practical control stacks, the law is often $u=-K\hat{x}$ rather than $-Kx$, which creates estimation-dependent performance and safety interpretation.
