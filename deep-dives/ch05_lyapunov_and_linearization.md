# Chapter 5 Deep Dive: Lyapunov Foundations, Stability Types, and Linearization Limits

## Why Lyapunov Stability Matters in Control

Lyapunov theory is central because it provides stability guarantees without requiring closed-form trajectory solutions.
That is crucial for nonlinear systems, where exact solutions are often unavailable.

In practical control design, Lyapunov arguments are used to:

- certify equilibrium behavior under model assumptions,
- reason about robustness margins and convergence trends,
- guide controller construction (for example in nonlinear and safety-filter methods later in this course).

## Formal Stability Definitions (Equilibrium at $x_e=0$)

For system

$$
\dot{x}=f(x),\qquad f(0)=0,
$$

we recall standard notions.

1. **Stable in the sense of Lyapunov**:
   for every $\varepsilon>0$, there exists $\delta>0$ such that
   $$\|x(0)\|<\delta \Rightarrow \|x(t)\|<\varepsilon\ \forall t\ge0.$$ 

2. **Asymptotically stable**:
   Lyapunov-stable and additionally
   $$\|x(0)\|<\delta \Rightarrow x(t)\to0\ \text{as}\ t\to\infty.$$ 

3. **Exponentially stable**:
   there exist $c,\lambda>0$ such that (locally or globally depending on domain)
   $$\|x(t)\|\le c e^{-\lambda t}\|x(0)\|.$$ 

Prefix with **global** only when the property holds for all admissible initial conditions, not just a neighborhood.

## Lyapunov Method Requirements

Given candidate $V(x)$, classical requirements are:

1. **Positive definiteness** of $V$:
   $$V(0)=0,\quad V(x)>0\ \forall x\neq0.$$

2. **Derivative condition** along trajectories:
   $$\dot{V}(x)=\nabla V(x)^T f(x).$$

3. **Sign condition** for desired claim type:
   - $\dot{V}\le0$ supports Lyapunov stability (with proper local conditions),
   - $\dot{V}<0$ supports asymptotic tendencies,
   - $\dot{V}\le0$ with invariance arguments (LaSalle) can still yield asymptotic stability.

4. **Global claim requirement**: conditions must hold globally, typically with growth condition such as radial unboundedness:
   $$V(x)\to\infty\ \text{as}\ \|x\|\to\infty.$$ 

For exponential stability, comparison inequalities are commonly used:

$$
\alpha_1\|x\|^2\le V(x)\le \alpha_2\|x\|^2,
\qquad
\dot{V}\le-\alpha_3\|x\|^2,
$$

which imply norm decay bounds with explicit exponential rate structure.

## How Lyapunov Candidates Are Created in Practice

Lyapunov candidates are usually not guessed randomly.
In practice, they are built from system structure, then verified against theorem conditions.

### Practical construction workflow

1. Define equilibrium and claim type first.
   Decide whether you need local/global and Lyapunov/asymptotic/exponential claims.

2. Choose a candidate template that matches model structure.
   Common choices:
   - linear systems: quadratic form $V=x^T P x$ with $P\succ0$,
   - mechanical systems: total energy (kinetic + potential),
   - polynomial nonlinear systems: polynomial candidates (often quadratic + higher-order terms),
   - control-affine designs: CLF-style candidates where $\dot{V}$ can be shaped by input.

3. Determine candidate parameters.
   - LTI case: solve Lyapunov equation
     $$A^T P + P A = -Q,\quad Q\succ0,$$
     to obtain constructive $P$.
   - Polynomial nonlinear case: coefficient search (for example via SOS methods).
   - Hand-tuned candidates: tune coefficients so $V$ and $\dot{V}$ satisfy desired inequalities on target region.

4. Verify conditions explicitly.
   Check positive definiteness, compute
   $$\dot{V}=\nabla V^T f,$$
   and determine sign and domain where inequalities hold.

5. Estimate certified region.
   Use sign-valid domain and candidate sublevel sets
   $$\Omega_c=\{x:V(x)\le c\}$$
   as attraction/validity estimates when applicable.

6. Validate numerically after proof checks.
   Simulation is used to check consistency and conservativeness, not to replace theorem conditions.

### Mini-example from this chapter

For

$$
\dot{x}=-(1+k_p)x+0.2x^3,
$$

choose the standard quadratic candidate

$$
V(x)=\frac{1}{2}x^2.
$$

Then

$$
\dot{V}=x\dot{x}=x^2\left(-(1+k_p)+0.2x^2\right),
$$

so local negativity is immediate from inequality algebra:

$$
|x|<\sqrt{\frac{1+k_p}{0.2}}.
$$

This illustrates the usual pattern: choose a structurally natural candidate, compute $\dot{V}$ exactly, then extract region and claim scope from sign conditions.

## How Stability Is Actually Determined in Practice

The practical workflow used in this chapter is:

1. Choose equilibrium and candidate $V$.
2. Compute $\dot{V}=\nabla V^T f$ exactly.
3. Find region where sign conditions hold.
4. Classify stability type supported by those conditions (local/global, asymptotic/exponential, etc.).
5. Use simulations as consistency checks, not proof replacements.

This ordering is important: theorem conditions first, simulation interpretation second.

## How the Lyapunov Candidate and Derivative Are Used in Linearization Theory

Chapter 5 intentionally uses the same candidate $V$ for both nonlinear and linearized dynamics so we can compare like with like.

For a nonlinear model near equilibrium $x_e$,

$$
\dot{x}=f(x)=A(x-x_e)+r(x),\qquad
A=\left.\frac{\partial f}{\partial x}\right|_{x_e},\qquad
r(x)=\mathcal{O}(\|x-x_e\|^2).
$$

Given differentiable $V$, the derivative splits into a first-order term and a higher-order correction:

$$
\dot{V}_{nl}
=\nabla V^T f(x)
=\underbrace{\nabla V^T A(x-x_e)}_{\dot{V}_{lin}}
+\underbrace{\nabla V^T r(x)}_{\text{nonlinear remainder in }\dot{V}}.
$$

This decomposition is the direct bridge between Lyapunov analysis and linearization theory:

1. $\dot{V}_{lin}$ tells you what first-order local theory predicts.
2. $\nabla V^T r(x)$ tells you how nonlinear terms alter that prediction as state magnitude grows.
3. Agreement of $\dot{V}_{lin}$ and $\dot{V}_{nl}$ near equilibrium supports local linearization validity.
4. Divergence away from equilibrium indicates first-order limits, not necessarily instability.

In this chapter's scalar model,

$$
\dot{x}=-(1+k_p)x+0.2x^3,\qquad
V(x)=\frac{1}{2}x^2,
$$

so

$$
\dot{V}_{lin}=-(1+k_p)x^2,\qquad
\dot{V}_{nl}=x\dot{x}=x^2\left(-(1+k_p)+0.2x^2\right)=\dot{V}_{lin}+0.2x^4.
$$

The term $0.2x^4$ is exactly the nonlinear correction omitted by linearization.
That is why linearized Lyapunov predictions are strongest near $x=0$ and weaken as $|x|$ increases.

## Chapter-Specific Model and Candidate

The chapter analyzes nonlinear closed-loop dynamics

$$
\dot{x}=f_{nl}(x)=-(1+k_p)x+0.2x^3,
$$

and linearization around $x_e=0$:

$$
\dot{x}=f_{lin}(x)=-(1+k_p)x.
$$

Using

$$
V(x)=\frac{1}{2}x^2,
$$

we get

$$
\dot{V}=x\dot{x}=x^2\left(-(1+k_p)+0.2x^2\right).
$$

Thus local negativity condition is

$$
|x|<\sqrt{\frac{1+k_p}{0.2}}.
$$

This yields a local certificate region for this candidate/model pair.

## Why This Does Not Automatically Prove Global Stability

Even strong-looking simulated decay cannot upgrade a local certificate to a global theorem by itself.
Global claims would require conditions that hold for all relevant states, not only tested trajectories and neighborhoods.

This is a core pedagogical point of Chapter 5: claim scope must match condition scope.

## Linearization Validity Is a Different Question

Linearization quality is assessed through mismatch

$$
\Delta x(t)=x_{nl}(t)-x_{lin}(t).
$$

- small $|\Delta x|$ near equilibrium indicates useful local approximation,
- increasing mismatch for larger $|x_0|$ shows approximation limits.

This is about model fidelity, not directly about stability proof class.

## How to Read Chapter Figures

### Figure 1: Nonlinear Trajectories + Local/Far Linearization Overlay

Use Figure 1 to separate two questions that are often mixed:

1. Do nonlinear trajectories move toward equilibrium for the tested $x_0$ set?
2. How closely does the linearized model reproduce nonlinear transients at small vs larger $|x_0|$?

Panel-specific purpose:
- Panel 1 (all nonlinear trajectories): behavior overview across initial conditions.
- Panel 2 (paired overlays): model-fidelity check under matched control/initialization.

Interpretation:
- near-origin overlays should be close (local Jacobian model is informative),
- farther overlays should drift (higher-order terms matter).

Limitation:
Figure 1 is behavior evidence, not a stand-alone stability proof.

### Figure 2: Lyapunov Candidate and Derivative Diagnostics

Figure 2 is the theorem bridge: it shows Lyapunov quantities directly, not only trajectories.

Panel-specific purpose:
- Panel 1 ($V$ traces): checks whether the chosen storage function tends to decrease.
- Panel 2 ($\dot{V}_{nl}$ with representative $\dot{V}_{lin}$ overlays): compares nonlinear derivative behavior to first-order linearized prediction.
- Panel 3 (derivative gaps): separates nonlinear-model remainder effects
  $$
  \dot{V}_{nl}-\dot{V}_{lin}
  $$
  from numerical differentiation effects
  $$
  \dot{V}_{sampled}-\dot{V}_{nl}.
  $$

Interpretation:
- If $\dot{V}_{lin}$ and $\dot{V}_{nl}$ track closely near origin, local linearization theory is consistent.
- If remainder gap grows with state magnitude, that is expected first-order limitation.
- Sampled-derivative mismatch should be interpreted as numerical artifact level, not physical instability by itself.

### Figure 3: Linearization Error Scaling with $|x_0|$

Figure 3 turns local-validity intuition into a measurable trend.

Panel-specific purpose:
- Panel 1: time evolution of $|x_{nl}-x_{lin}|$ (when mismatch appears and how it evolves).
- Panel 2: summary curve of max mismatch vs $|x_0|$ (how approximation quality degrades with distance from expansion point).
- Panel 3: state-domain map of $\dot{V}_{nl}(x)$ and $\dot{V}_{lin}(x)$ with local-certification boundaries.
  This panel ties mismatch growth back to where nonlinear derivative terms alter sign/magnitude relative to linearized expectations.

Interpretation:
increasing error with $|x_0|$ is expected for first-order models.
This figure quantifies that dependence and calibrates where linearized reasoning is reliable in practice.

## Assumptions Behind the Chapter's Stability Claims

Claims in this chapter are local and model-dependent unless explicitly upgraded.
You should always check:

1. equilibrium is correctly defined and matched to model/controller pair,
2. candidate $V$ is positive definite on claimed domain,
3. derivative sign condition is evaluated on the same claimed domain,
4. linearization is evaluated near the expansion point,
5. numerical differentiation artifacts are not misinterpreted as theorem violations.

This separation of assumptions prevents scope creep from local evidence to global claims.

## Practical Verification Checklist

Before moving to Chapter 6, confirm:

1. you can compute $\dot{V}$ exactly from $V$ and $f(x)$,
2. you can classify claim type (Lyapunov/asymptotic/exponential) from inequalities,
3. you can distinguish theorem evidence from simulation consistency checks,
4. you can explain why linearization quality and stability proof quality are related but different questions.

## Common Misreadings to Avoid

1. "Decreasing $V$ in simulation implies global asymptotic stability."
No. It supports only what proven conditions support.

2. "Linearization works for one initial condition, so it is globally valid."
No. Linearization is local unless additional structure is proven.

3. "Sampled derivative noise invalidates Lyapunov method."
No. It typically reflects numerical differentiation/discretization effects.

## Bridge to Chapter 6

Chapter 6 shifts from stability certification language to controller tradeoff language:
state regulation quality versus effort cost in state-feedback/LQR-style interpretation.
