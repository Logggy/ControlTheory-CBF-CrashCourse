# Chapter 3 Deep Dive: Controllability and Observability as Non-Negotiable Design Preconditions

## Why This Chapter Is a Structural Gate

Most new learners try to tune gains first and ask structural questions later.
This chapter teaches the opposite order, which is the correct engineering order.

For a linear system, controllability and observability are feasibility properties of the model architecture:

- controllability answers whether the actuator pathways can influence required state directions,
- observability answers whether sensor pathways can reveal required state directions.

If either fails in critical modes, tuning cannot fix it.

This chapter is therefore a design gatekeeper chapter, not a tuning chapter.

## Learning Goals

By the end of this chapter, a first-time learner should be able to:

1. State formal rank-test definitions for controllability and observability.
2. Apply PBH mode-level tests and interpret which mode is blocked.
3. Explain why an unstable uncontrollable mode cannot be stabilized by state feedback.
4. Explain why two different internal states can produce nearly identical output trajectories when observability fails.
5. Propose architectural remedies when tests fail.

## System Model and Symbol Definitions

We use continuous-time linear dynamics:

$$
\dot{x}=Ax+Bu, \qquad y=Cx,
$$

with:

- $x\in\mathbb{R}^n$: state,
- $u\in\mathbb{R}^m$: control input,
- $y\in\mathbb{R}^p$: measured output.

Interpretation of matrices:

- $A$: internal state coupling and natural modal structure,
- $B$: input pathways into state channels,
- $C$: sensor pathways from state channels to output.

## Formal Controllability Theory

### Kalman Controllability Matrix

$$
\mathcal{C}=[B\;AB\;A^2B\;\cdots\;A^{n-1}B].
$$

Condition:

$$
\mathrm{rank}(\mathcal{C})=n \iff (A,B) \text{ controllable}.
$$

Meaning:
All state directions are reachable (in linear reachability sense) through input over finite time.

### PBH Controllability Test (Mode-Level)

For each eigenvalue $\lambda\in\sigma(A)$:

$$
\mathrm{rank}([\lambda I-A\;\;B])=n.
$$

If this fails for one eigenvalue, that mode is uncontrollable.
PBH is mode-specific and diagnostically richer than a single rank number.

## Formal Observability Theory

### Kalman Observability Matrix

$$
\mathcal{O}=\begin{bmatrix}C\\CA\\CA^2\\\vdots\\CA^{n-1}\end{bmatrix}.
$$

Condition:

$$
\mathrm{rank}(\mathcal{O})=n \iff (A,C) \text{ observable}.
$$

Meaning:
State can be reconstructed uniquely from input-output history in the ideal linear model.

### PBH Observability Test (Mode-Level)

For each eigenvalue $\lambda\in\sigma(A)$:

$$
\mathrm{rank}\!\left(\begin{bmatrix}\lambda I-A\\C\end{bmatrix}\right)=n.
$$

Failure indicates an unobservable mode.

## Why Uncontrollable Unstable Modes Are Fundamentally Dangerous

Suppose one mode has $\Re(\lambda)>0$ and is uncontrollable.
Then no feedback law of the form $u=Kx$ can move that eigenvalue to stability.

Intuition:
feedback can only act where $B$ injects influence.
If a mode has no effective pathway from input, closed-loop feedback cannot alter its instability.

This is why the notebook's uncontrollable example can show active control effort while unstable state still grows.

## Why Unobservable Modes Can Hide Serious Internal Behavior

Observability failure means there exists nonzero state component invisible at output.

So two different initial states can produce essentially the same output trajectory while internal dynamics differ.

Practical consequence:

- output-only validation can be misleading,
- observer or estimator quality cannot be trusted without observability,
- safety logic that relies on hidden-state estimates can fail silently if observability assumptions are violated.

## Notebook System Suite and Intent

The chapter intentionally uses three systems:

1. benchmark system with full structure,
2. uncontrollable unstable example,
3. unobservable hidden-mode example.

This controlled contrast allows one chapter to demonstrate both architectural failure types clearly.

## How to Read the Figures

### Figure 1: Structural Dashboard (Rank + PBH)

Read this first.

- rank bars provide system-level pass/fail overview,
- PBH matrix identifies which exact modes are blocked.

Design rule:
if Figure 1 fails for a required mode, do not proceed to gain tuning as if structure were valid.

### Figure 2: Uncontrollable Mode Demonstration

Figure 2 is split for clarity:

1. unstable uncontrollable state with analytic growth reference,
2. actuated state behavior,
3. control-input activity.

Interpretation:
control can act strongly in reachable channels while unstable unreachable mode still dominates long-term behavior.

### Figure 3: Unobservable Mode Demonstration

Figure 3 is split into output and hidden-state evidence:

1. output overlap and output difference,
2. hidden-state trajectories,
3. visible-gap versus hidden-gap magnitude comparison.

Interpretation:
small output mismatch does not imply small internal mismatch when observability fails.

## Typical Beginner Misconceptions (and Corrections)

1. "If input is active, all unstable behavior can be corrected."
False. Input activity is not the same as modal reachability.

2. "Good output tracking proves internal-state quality."
False when observability is deficient.

3. "Rank deficiency can be overcome by stronger gains."
False. Rank/PBH failures are structural.

4. "One rank check is enough for all operating points."
Only true for fixed LTI model under current assumptions. Linearized or scheduled models can change structure with operating point.

## Practical Design Actions When Tests Fail

If controllability is insufficient:

- redesign actuator placement,
- add actuation channels,
- reformulate controlled outputs/objectives.

If observability is insufficient:

- redesign sensor placement,
- add measurements,
- fuse additional modalities,
- revise estimator assumptions.

These are architecture decisions, not gain-tuning decisions.

## Why This Chapter Matters for Later CBF Work

Control Barrier Function methods assume control can enforce safety inequalities in required directions.
If relevant modes are uncontrollable, CBF constraints can become structurally infeasible.

Similarly, if key state directions are unobservable, estimated-state safety margins can be misleading.

So Chapter 3 is directly relevant to safe-control implementation quality.

## Verification Checklist (What to Confirm Before Advancing)

1. Kalman rank checks computed and interpreted for each model.
2. PBH mode-level checks identify blocked modes explicitly.
3. Uncontrollable example shows unstable growth despite active input.
4. Unobservable example shows hidden-state divergence under output overlap.
5. Design implications (architecture versus tuning) are clearly stated.

## Bridge to Chapter 4

With structure validated, we can analyze controller mechanisms under realistic constraints.
Chapter 4 studies P/PI behavior under bias and actuator saturation, introducing integral-memory and windup language that later generalizes to optimization-based constrained control.
