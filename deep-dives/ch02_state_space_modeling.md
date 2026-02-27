# Chapter 2 Deep Dive: State-Space Form as the Core Language of Modern Control

## Why This Chapter Matters

Once systems have multiple interacting states, scalar equations become hard to manage and reason about.
State-space form solves this by representing dynamics with structured matrices.
This is not merely notational convenience; it exposes coupling, actuation pathways, and measurement structure explicitly.

If Chapter 1 taught you how to read one differential equation, Chapter 2 teaches you how to read an entire coupled dynamical architecture.

This chapter centers the double-integrator because it is both simple and foundational:

- simple enough for closed-form derivations (STM, exact ZOH maps),
- rich enough to show damping/oscillation/effort tradeoffs under feedback,
- common enough to appear as a local model in robotics, autonomous vehicles, and aerospace guidance.

If this chapter is fully understood, later constraints-and-safety methods feel like layered extensions rather than new unrelated topics.

## Interpretive Meaning of $(A,B,C,D)$

### Matrix $A$

$A$ captures autonomous state coupling.
Each entry tells how one state component influences another state's derivative.
For the double integrator:

$$
A=\begin{bmatrix}0 & 1\\0 & 0\end{bmatrix},
$$

position derivative equals velocity, and velocity has no autonomous restoring term.

### Matrix $B$

$B$ defines where input enters the system.
If a state channel is missing from $B$, direct actuation on that channel is unavailable.
This point becomes critical in controllability analysis.

### Matrices $C,D$

$C$ and $D$ define measured outputs.
Controllers and observers often rely on output rather than full state, so output structure is not optional bookkeeping.

## Closed-Loop Dynamics Through Feedback

With $u=-Kx$, closed-loop dynamics become:

$$
\dot{x}=(A-BK)x.
$$

This formula is the backbone of linear state-feedback reasoning.
Tuning $K$ means reshaping $A-BK$.
Its eigenvalues determine dominant modal behavior:

- real parts control decay/growth,
- imaginary parts control oscillation frequency.

Important terminology clarification:
- eigenvalues belong to the state matrix ($A$ or $A_{cl}$), not to the input matrix $B$ in this context,
- $B$ determines how control enters and which modes can be actuated/excited.

## Formal State Transition Matrix (STM) Representation

To make propagation language consistent with modern controls, we now introduce STM notation explicitly.

For linear time-varying dynamics

$$
\dot{x}(t)=A(t)x(t)+B(t)u(t),
$$

the solution from $t_0$ to $t$ is

$$
x(t)=\Phi(t,t_0)x(t_0)+\int_{t_0}^{t}\Phi(t,\tau)B(\tau)u(\tau)\,d\tau.
$$

Here $\Phi(t,t_0)$ is the state transition matrix of the homogeneous system and satisfies:

$$
\frac{\partial}{\partial t}\Phi(t,t_0)=A(t)\Phi(t,t_0),\qquad \Phi(t_0,t_0)=I,
$$

with composition property

$$
\Phi(t,t_1)\Phi(t_1,t_0)=\Phi(t,t_0).
$$

For LTI closed-loop dynamics $\dot{x}=A_{cl}x$, this simplifies to

$$
\Phi_{cl}(t,t_0)=e^{A_{cl}(t-t_0)},\qquad x(t)=\Phi_{cl}(t,t_0)x(t_0).
$$

This is the formal object we will reuse going forward whenever linear propagation appears.

## How to Formulate the STM from $\dot{x}$ (and What It Is Built From)

This is the most important clarification:
the STM is built from the **state-to-state dynamics matrix** in the homogeneous part of $\dot{x}$.

For linear dynamics

$$
\dot{x}=A(t)x+B(t)u,
$$

the STM is defined by

$$
\dot{\Phi}(t,t_0)=A(t)\Phi(t,t_0),\qquad \Phi(t_0,t_0)=I.
$$

So yes, it is built directly from the same model components that define $\dot{x}$, specifically the coefficient multiplying $x$.
Input terms $B(t)u(t)$ do not disappear from the full state solution, but they are handled by the convolution/integral term, not by the homogeneous STM itself.

### Where the matrix exponential comes from (before examples)

Start from the homogeneous scalar equation:

$$
\dot{x}=ax.
$$

Write propagation as $x(t)=\phi(t,t_0)x(t_0)$.
Then $\phi$ must satisfy

$$
\dot{\phi}=a\phi,\qquad \phi(t_0,t_0)=1,
$$

so $\phi(t,t_0)=e^{a(t-t_0)}$.

Now generalize to vector LTI dynamics:

$$
\dot{x}=Ax.
$$

Assume

$$
x(t)=\Phi(t,t_0)x(t_0).
$$

Because this must hold for any initial state $x(t_0)$, $\Phi$ must satisfy

$$
\dot{\Phi}(t,t_0)=A\Phi(t,t_0),\qquad \Phi(t_0,t_0)=I.
$$

The unique solution is the matrix exponential:

$$
\Phi(t,t_0)=e^{A(t-t_0)}:=\sum_{k=0}^{\infty}\frac{(A(t-t_0))^k}{k!}.
$$

Why this series is the right object:

$$
\frac{d}{dt}e^{A(t-t_0)}=
\sum_{k=1}^{\infty}\frac{A^k(t-t_0)^{k-1}}{(k-1)!}
=A\sum_{k=0}^{\infty}\frac{(A(t-t_0))^k}{k!}
=Ae^{A(t-t_0)},
$$

and at $t=t_0$, the series gives $I$.
So it satisfies exactly the STM defining IVP.

Modal intuition:
if $A=V\Lambda V^{-1}$, then

$$
e^{A\Delta t}=V e^{\Lambda\Delta t}V^{-1},
$$

so each eigenmode contributes a scalar exponential $e^{\lambda_i \Delta t}$, matching the scalar $\dot{x}=ax$ story mode-by-mode.

For LTV systems, this simple $e^{A(t-t_0)}$ form generally does not hold unless matrices commute in time; that is why we define STM through $\dot{\Phi}=A(t)\Phi$ directly.

### Practical recipe (general linear case)

1. Start from $\dot{x}=A(t)x+B(t)u$.
2. Isolate homogeneous dynamics: $\dot{x}_h=A(t)x_h$.
3. Build matrix IVP for $\Phi$: $\dot{\Phi}=A(t)\Phi$, $\Phi(t_0,t_0)=I$.
4. Solve that IVP (analytically if possible, numerically otherwise).
5. Reconstruct full state:
   $$
   x(t)=\Phi(t,t_0)x(t_0)+\int_{t_0}^{t}\Phi(t,\tau)B(\tau)u(\tau)\,d\tau.
   $$

### Example 1: LTI scalar (Chapter 1 form)

$$
\dot{x}=ax+bu.
$$

Homogeneous part: $\dot{x}_h=ax_h$, so

$$
\Phi(t,t_0)=e^{a(t-t_0)}.
$$

Then

$$
x(t)=e^{a(t-t_0)}x(t_0)+\int_{t_0}^{t}e^{a(t-\tau)}b\,u(\tau)\,d\tau.
$$

For constant input $u_c$, that integral reduces to the familiar closed form from Chapter 1.

### Example 2: LTI double integrator (this chapter)

Open-loop model:

$$
\dot{x}=Ax+Bu,\quad
A=\begin{bmatrix}0&1\\0&0\end{bmatrix},\quad
B=\begin{bmatrix}0\\1\end{bmatrix}.
$$

Important clarification:
the statement $A^2=0$ is specific to this **LTI double-integrator matrix**.
It is not a general LTV statement.

Write powers of $A$ explicitly:

$$
A=
\begin{bmatrix}
0 & 1\\
0 & 0
\end{bmatrix},\qquad
A^2=
\begin{bmatrix}
0 & 1\\
0 & 0
\end{bmatrix}
\begin{bmatrix}
0 & 1\\
0 & 0
\end{bmatrix}
=
\begin{bmatrix}
0 & 0\\
0 & 0
\end{bmatrix}.
$$

So $A^k=0$ for all $k\ge 2$.
Now use the matrix-exponential series:

$$
e^{A\Delta t}
=I + A\Delta t + \frac{(A\Delta t)^2}{2!} + \frac{(A\Delta t)^3}{3!}+\cdots.
$$

Because $(A\Delta t)^2=\Delta t^2 A^2=0$, every term from second order onward vanishes:

$$
e^{A\Delta t}=I+A\Delta t.
$$

Substituting $A$ gives

$$
e^{A\Delta t}=I+A\Delta t
=\begin{bmatrix}1&\Delta t\\0&1\end{bmatrix}.
$$

So the STM here is explicit and simple. This is exactly why this model is pedagogically valuable.

You can do the same with the input map:

$$
\Gamma=\int_0^{\Delta t}e^{A\tau}B\,d\tau
=\int_0^{\Delta t}(I+A\tau)B\,d\tau
=\Delta t\,B+\frac{\Delta t^2}{2}AB.
$$

For this model, that evaluates to

$$
\Gamma=
\begin{bmatrix}
\frac{\Delta t^2}{2}\\
\Delta t
\end{bmatrix},
$$

which is why exact ZOH and Euler differ in the position-input coupling term.

Under state feedback $u=-Kx$, replace $A$ by $A_{cl}=A-BK$ and use

$$
\Phi_{cl}(t,t_0)=e^{A_{cl}(t-t_0)}.
$$

### Example 3: LTV scalar

$$
\dot{x}=a(t)x+b(t)u.
$$

Then

$$
\Phi(t,t_0)=\exp\!\left(\int_{t_0}^{t}a(\tau)\,d\tau\right),
$$

and the full solution is

$$
x(t)=\Phi(t,t_0)x(t_0)+\int_{t_0}^{t}\Phi(t,\tau)b(\tau)u(\tau)\,d\tau.
$$

Same structure as LTI, but now propagation rate varies with time.

### Example 4: Nonlinear dynamics (local STM via linearization)

For nonlinear dynamics

$$
\dot{x}=f(x,u,t),
$$

there is no single global linear STM that propagates the full state exactly for all initial conditions.
Instead, around a nominal trajectory $(x^\star(t),u^\star(t))$, perturbations satisfy

$$
\delta\dot{x}=A(t)\delta x + B(t)\delta u,\quad
A(t)=\left.\frac{\partial f}{\partial x}\right|_{x^\star,u^\star},\quad
B(t)=\left.\frac{\partial f}{\partial u}\right|_{x^\star,u^\star}.
$$

The STM of this **variational system** is built from that Jacobian $A(t)$:

$$
\delta x(t)=\Phi_\delta(t,t_0)\delta x(t_0)+\int_{t_0}^{t}\Phi_\delta(t,\tau)B(\tau)\delta u(\tau)\,d\tau.
$$

So for nonlinear systems, STM is still crucial, but as a local tool for perturbation propagation, sensitivity analysis, and observer/filter design.

## Continuous and Sampled Views

The model is continuous in theory, but digital implementation is sampled.
In sampled form, we write

$$
x_{k+1}=\Phi_k x_k+\Gamma_k u_k.
$$

For exact ZOH discretization over one sample:

$$
\Phi_k=e^{A\Delta t},\qquad \Gamma_k=\int_0^{\Delta t}e^{A\tau}B\,d\tau.
$$

For Euler stepping:

$$
\Phi_k\approx I+\Delta tA,\qquad \Gamma_k\approx \Delta tB.
$$

In this chapter's double-integrator, $A^2=0$, so $e^{A\Delta t}=I+\Delta tA$ exactly.
The input map $\Gamma_k$ still differs between exact ZOH and Euler, which is why STM-based comparisons are pedagogically useful.

## How to Read the Chapter Figures

### Figure 1: Time-domain states and input

Read all panels together.
State convergence without unreasonable input demand is different from state convergence with excessive actuation.
Control quality is a joint statement about trajectory and effort.

Also read this figure as a mode check:
- faster decay in state traces corresponds to more negative pole real parts,
- stronger oscillation corresponds to larger pole imaginary magnitude.
So Figure 1 is where spectral predictions become visible in raw time-domain behavior.

### Figure 2: Phase portrait, eigenvalue sweep, and pole map

Figure 2 now has three linked panels:

1. baseline phase portrait with vector field,
2. phase trajectories under multiple gain choices,
3. pole map for those gain choices.

How to use them together:
- panel 3 tells you how eigenvalues move when gains change,
- panel 2 shows how those eigenvalue changes alter trajectory geometry,
- panel 1 gives the local flow field interpretation for the baseline design.

This directly answers the “how do poles affect the phase plot?” question in one place.

### Figure 3: Norm versus exponential envelope

This figure answers a specific question: is observed contraction broadly consistent with pole-based decay expectations?

Top panel:
- state norm $\|x(t)\|_2$,
- reference exponential using $\sigma=\min |\Re(\lambda_i)|$.

Bottom panel:
- estimated instantaneous decay rate $-\frac{d}{dt}\log\|x(t)\|_2$,
- reference line at $\sigma$.

Interpretation:
- positive decay-rate estimate indicates contraction,
- oscillatory mode mixing causes local variation around the simple reference.

So Figure 3 is a diagnostic bridge between eigenvalue theory and measured decay behavior.

### Figure 4: STM reconstruction view

This is the formal tie-in figure for the chapter.
It compares simulation, continuous-time STM propagation, and sampled STM recursion.
If sampled STM is closer to simulation than continuous STM, that is expected in this notebook:
- simulation uses Euler updates,
- sampled STM uses the same one-step recursion,
- continuous STM is exact flow of the ODE between samples.

So the mismatch is a discretization/integration-modeling effect, not a failure of STM theory.

### Figure 5: Output view

This figure now explicitly shows why output matches state in this setup.

Because

$$
y=Cx+Du,\quad C=[1\;0],\quad D=0,
$$

we have $y=x_1$ by construction.
The lower panel plots $y-x_1$ directly to verify that identity numerically.
Later observer chapters will use this same output-structure logic when only partial state is measured.

## Why This Chapter Is a Pedagogical Pivot

From here onward, almost every advanced method is formulated in state-space language:

- LQR and Riccati equations,
- observer and Kalman design,
- CBF and CLF constraints in control-affine form,
- optimization-based safety filters.

If matrix interpretation is weak, these topics feel procedural.
If matrix interpretation is strong, these topics feel like coherent extensions.

## Frequent Misreadings to Avoid

1. "Poles tell the whole story."
Poles are crucial but not sufficient; actuator limits, noise, and discretization still matter.

2. "If state converges, design is done."
You must also report control effort and implementation feasibility.

3. "Discrete simulation exactly represents continuous model."
It is an approximation whose quality depends on $\Delta t$ and stiffness/coupling scales.

## Assumptions and Units Discipline

To keep interpretation rigorous, always state:

1. whether model is continuous-time or discrete-time,
2. whether matrices are time-varying or constant,
3. what sampling period $\Delta t$ is used,
4. what physical units each state and input carries.

In this chapter's double-integrator interpretation:

- position has length units,
- velocity has length/time units,
- input has length/time$^2$ units.

Keeping units explicit helps detect scaling mistakes in feedback gains and discretization maps.

## Verification Checklist Before Advancing

You should be able to do all of the following without code execution:

1. Write $A,B,C,D$ for the double integrator and explain each entry physically.
2. Form $A_{cl}=A-BK$ and predict qualitative transient changes from pole movement.
3. Define STM by IVP and state when matrix exponential form applies.
4. Derive why $A^2=0$ implies $e^{A\Delta t}=I+A\Delta t$ for this specific model.
5. Explain why sampled STM can match Euler simulation more closely than continuous STM sampled at grid points.

## Bridge Forward

Next chapter asks a prerequisite question before any gain tuning:
are the modeled dynamics controllable and observable?
That step is the structural gatekeeper for everything that follows.
From this point onward, where linear propagation appears, we use STM notation first and then specialize to sampled maps when implementing numerically.
