# Chapter 1 Deep Dive: State, Dynamics, and Equilibrium as a Learning Foundation

## Why This Chapter Exists

Most beginners in control theory memorize equations before they understand what those equations are saying.
That approach fails later, because advanced methods (LQR, observers, CBFs, MPC) all assume you can interpret dynamics structurally.
This chapter is intentionally foundational and conceptual: we are learning how to think like a control engineer, not just how to run a script.

The first-order model is not "too simple"; it is deliberately minimal so every term can be interpreted completely.
In a one-state model, nothing is hidden: every coefficient, every sign, and every change in trajectory is traceable.

## Core Terms Explained Thoroughly

### State $x(t)$

A state is the minimal internal memory of the system.
If two copies of the system share the same state now and receive the same future input, they should evolve identically under the model.
This is what makes state such a powerful abstraction: it compresses relevant history into a current variable.

### Input $u(t)$

Input is the channel where we intentionally influence dynamics.
Control design is fundamentally about choosing $u(t)$ so the resulting state trajectory satisfies performance and safety objectives.

### Dynamics $\dot{x}=ax+bu$

This equation is a causal rule.
The term $ax$ says the system's current state influences its own rate of change.
The term $bu$ says input influence is scaled before it affects motion.
Sign and magnitude both matter:

- If $a<0$, the state term is self-correcting (decay tendency).
- If $a>0$, the state term is self-amplifying (growth tendency).

### Equilibrium $x^*$

Equilibrium is not a command target by itself; it is the state where instantaneous change is zero for a given constant input.
Setting $\dot{x}=0$ gives:

$$
x^*=-\frac{b}{a}u_c.
$$

So equilibrium moves when input moves.
This is why a piecewise input generates a piecewise equilibrium story.

### Time Constant $\tau$

For a stable first-order mode ($a<0$), $\tau=1/|a|$ describes memory decay speed.
Smaller $\tau$ means faster forgetting of initial condition.
Larger $\tau$ means slower response.

## Theory-to-Experiment Logic

The recommended chapter workflow is deliberate:

1. Define model and assumptions.
2. Compute predicted qualitative behavior from equations.
3. Run simulation.
4. Compare simulation against prediction.
5. Explain discrepancies through discretization or model assumptions.

This sequence prevents post-hoc storytelling.
When you predict first, your simulation becomes a test, not an illustration.

## How the Analytic Solution Is Derived (Step by Step)

For each interval where input is constant, the dynamics are

$$
\dot{x}=ax+bu_c.
$$

This is a first-order linear nonhomogeneous ODE. The standard control-theory decomposition is:

1. homogeneous (natural, zero-input) response,
2. particular (forced, zero-state) response.

That decomposition is valid because the differential operator is linear.

### Why exponentials appear in $\dot{x}=ax$

The homogeneous equation is

$$
\dot{x}_h=ax_h.
$$

This can be solved by separation of variables:

$$
\frac{d x_h}{dt}=a x_h
\Rightarrow
\frac{1}{x_h}d x_h = a\,dt
\Rightarrow
\ln|x_h|=at+c
\Rightarrow
x_h(t)=Ce^{at}.
$$

So the exponential is not arbitrary; it appears because it is the function whose derivative is proportional to itself.
Equivalent operator view: exponentials are eigenfunctions of differentiation,

$$
\frac{d}{dt}e^{\lambda t}=\lambda e^{\lambda t},
$$

and our equation enforces $\lambda=a$.

### Where the particular solution comes from

For constant forcing $bu_c$, a constant trial function is the natural choice (method of undetermined coefficients).
Let $x_p$ be constant, so $\dot{x}_p=0$. Then

$$
0=ax_p+bu_c
\Rightarrow
x_p=-\frac{b}{a}u_c=x^*.
$$

This is the equilibrium associated with that constant input regime.

### Why the full solution is a sum

For linear equations, if $x_h$ solves the homogeneous part and $x_p$ is one particular solution, then $x_h+x_p$ solves the full equation. Therefore

$$
x(t)=x^*+Ce^{at}.
$$

Applying interval-start condition $x(t_0)=x_0$ gives

$$
C=(x_0-x^*)e^{-at_0},
$$

so

$$
\boxed{x(t)=x^*+\big(x(t_0)-x^*\big)e^{a(t-t_0)}}.
$$

Interpretation:
- $x^*$ is where constant forcing wants the state to settle.
- $x(t_0)-x^*$ is mismatch to that level at interval start.
- $e^{a(t-t_0)}$ propagates mismatch through natural dynamics.

### Variation-of-constants view (same formula, broader perspective)

Set $x(t)=e^{at}v(t)$. Substitution gives

$$
\dot{v}(t)=bu_c e^{-at}.
$$

Integrating $\dot{v}$ and multiplying back by $e^{at}$ yields the same closed form.
This viewpoint is useful because it extends directly to time-varying forcing $u(t)$.

### Why the chapter solution is piecewise

Input changes at $t_s$, so the model has two constant-input intervals:

- Interval 1 ($t<t_s$):
  $$
  x_1(t)=x^*_{\text{before}}+(x_0-x^*_{\text{before}})e^{at}.
  $$
- Switching state:
  $$
  x_s=x_1(t_s).
  $$
- Interval 2 ($t\ge t_s$):
  $$
  x_2(t)=x^*_{\text{after}}+(x_s-x^*_{\text{after}})e^{a(t-t_s)}.
  $$

Continuity is enforced through $x_s$:

$$
x(t_s^-)=x(t_s^+)=x_s.
$$

This is exactly the logic implemented in `analytic_piecewise(...)`: same derivation, interval by interval, with continuity at the switching boundary.

## Side Note: What Changes If the ODE Is Nonlinear, and How This Relates to LTI vs LTV

The closed form in Step 4 is simple because the model is linear with constant coefficients on each interval:

$$
\dot{x}=a x + b u_c.
$$

When we move away from that structure, analytic solutions generally become harder and sometimes impossible to express with elementary functions.

### How we know a system is linear

For a state equation $\dot{x}=f(x,t,u)$, linearity means the map from state and input to $\dot{x}$ is affine-free and satisfies superposition.
In control form, a linear model can be written as

$$
\dot{x}=A(t)x+B(t)u.
$$

Equivalent scalar test:
- linear terms: $x$, $\dot{x}$, and $u$ appear only to first power,
- no products like $xu$,
- no nonlinear functions of state/input like $x^2$, $\sin(x)$, $|x|$, $e^x$.

If any of those appear in the dynamics, the model is nonlinear.

### LTI versus LTV

Once linearity is established, time dependence in coefficients decides whether the model is time-invariant or time-variant.

- Linear time-invariant (LTI):
  $$
  \dot{x}=Ax+Bu
  $$
  where $A,B$ are constant matrices/scalars.
- Linear time-variant (LTV):
  $$
  \dot{x}=A(t)x+B(t)u
  $$
  where coefficients explicitly depend on time.

In this chapter, each interval is effectively scalar LTI because $a,b,u_c$ are constant on that interval.

### Why the LTI scalar solution has an exponential

For homogeneous LTI scalar dynamics,

$$
\dot{x}=a x,
$$

the derivative is proportional to the state itself, so the solution is exponential:

$$
x(t)=Ce^{at}.
$$

This is a direct consequence of the eigenfunction property of exponentials under differentiation.
In higher-dimensional LTI systems, the same idea becomes matrix exponential:

$$
\dot{x}=Ax \quad \Rightarrow \quad x(t)=e^{A(t-t_0)}x(t_0).
$$

### What changes for LTV linear systems

For

$$
\dot{x}=a(t)x+b(t)u(t),
$$

superposition still holds because the system is linear, but the homogeneous response is no longer a simple $e^{at}$ with constant $a$.
Instead,

$$
x_h(t)=C\exp\!\left(\int_{t_0}^{t}a(\tau)\,d\tau\right).
$$

So exponentials remain, but through an integral of time-varying coefficients.
For vector LTV systems, the state-transition matrix $\Phi(t,t_0)$ replaces a simple matrix exponential unless special commutation conditions hold.

### What changes for nonlinear systems

For a nonlinear model like

$$
\dot{x}=f(x)+g(x)u,
$$

the decomposition used in Step 4 does not generally apply globally:
- there is no universal superposition principle,
- homogeneous/particular splitting is not generally valid in the linear sense,
- closed forms may not exist or may require special functions.

Typical workflow in modern controls:

1. solve numerically (Euler/RK methods),
2. analyze local behavior by linearizing around an equilibrium or trajectory,
3. use nonlinear tools (Lyapunov, invariance, CBF constraints) for guarantees beyond local linear behavior.

This is the key bridge to later chapters: CBF methods are designed exactly for nonlinear control-affine dynamics where closed-form trajectory formulas are usually unavailable.

## What Each Figure Teaches

### Figure 1: State and input timeline

This figure teaches regime interpretation.
The vertical switch marker divides the trajectory into two differential equations (same $a,b$, different constant input).
Dashed equilibrium lines show where each regime is trying to drive state.

### Figure 2: Error-to-equilibrium and slope

This figure teaches mechanism.
Distance to active equilibrium tells whether the trajectory is above or below the local target.
Sampled slope approximates $\dot{x}$ and shows when direction changes occur.

### Figure 3: Vector-field view

This figure teaches geometry.
Plotting $\dot{x}$ versus $x$ reveals equilibrium as a zero crossing.
Two input regimes produce two vector fields; the switch is literally a switch between these fields.

### Figure 4: Analytic versus numeric

This figure teaches verification discipline.
If simulation and analytic solution disagree significantly under small $\Delta t$, investigate implementation or discretization choices.

## Important Theory Caveat

Simulation provides sampled evidence.
It does not by itself prove continuous-time claims unless numerical error and model assumptions are controlled.
In this chapter, analytic comparison strengthens confidence because we have a closed-form reference.

## Common Misconceptions (and Corrections)

1. "Equilibrium is always where we want to go."
Equilibrium is a property of dynamics + constant input; desired behavior may require changing input over time.

2. "A nice plot means the theory is correct."
A nice plot can still hide wrong signs, wrong units, or unstable behavior outside the tested region.

3. "One run is enough."
Robust understanding requires regime changes, edge cases, and parameter sensitivity checks.

## Assumptions Checklist for Chapter 1 Claims

The chapter's interpretations rely on specific assumptions:

1. The model is linear in state and input over the tested regime.
2. Coefficients $a,b$ are constant within each interval.
3. Input is piecewise constant with known switching time.
4. Numerical step size is small enough for Euler simulation to track closed-form behavior.

If any assumption changes (time-varying coefficients, nonlinear terms, noisy measurements), the same derivations do not transfer unchanged.

## What to Verify Before Moving Forward

Use this chapter as a mastery checkpoint:

1. You can derive equilibrium for any constant input level.
2. You can predict slope sign from $\dot{x}=ax+bu$ before plotting.
3. You can derive and explain $x(t)=x^*+(x(t_0)-x^*)e^{a(t-t_0)}$.
4. You can explain why piecewise input requires continuity at switch.
5. You can justify when simulation is acting as numerical confirmation versus when analytic proof is needed.

## Bridge to Chapter 2

Chapter 2 extends this exact logic to vector state-space form.
Nothing conceptually new is required beyond notation scaling:
state becomes vector, coefficients become matrices, but interpretation principles remain unchanged.
