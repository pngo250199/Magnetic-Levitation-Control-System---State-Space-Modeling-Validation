# Magnetic Levitation Control System — State-Space Modeling & Validation

**Academic project | EE210 Linear Systems | San José State University**

## Project Overview

Magnetic levitation is an inherently unstable control problem: a small change in the distance between a suspended ball and an electromagnet can cause the ball to move away from its equilibrium position. This project investigates how a feedback controller can stabilize that motion.

The objective is to derive a nonlinear electromechanical model, linearize it around a hovering operating point, design a full-state feedback controller, and evaluate the resulting system through Python simulations.

The same control principles are relevant to precision motion control, magnetic levitation transportation, robotic balancing, and drone hovering. This project is a mathematical and simulation study, not a physical MagLev prototype.

## Engineering Workflow

```mermaid
flowchart TD
    A[Nonlinear force model] --> B[Equilibrium operating point]
    B --> C[Jacobian linearization]
    C --> D[State-space matrices]
    D --> E[Stability, controllability and observability]
    E --> F[State-feedback pole placement]
    F --> G[Python numerical simulation]
    G --> H[Open-loop vs. closed-loop validation]
```

## 1. Nonlinear System Modeling

The system consists of a magnetic ball suspended below an electromagnet. Downward displacement is defined as positive.

The magnetic attraction is modeled by

$$F_{mag}=k_m\frac{i^2}{x^2}$$

where $x$ is the air gap, $i$ is the electromagnet current, and $k_m$ is the magnetic force coefficient.

Applying Newton's second law:

$$m\ddot{x}=mg-F_{mag}$$

The nonlinear equation of motion is therefore

$$\ddot{x}=g-\frac{k_m}{m}\frac{i^2}{x^2}$$

At the hovering equilibrium, velocity and acceleration are zero:

$$mg=k_m\frac{I_0^2}{X_0^2}$$

| Operating parameter | Value |
|---|---:|
| Gravitational acceleration, $g$ | 9.81 m/s² |
| Equilibrium air gap, $X_0$ | 0.05 m |
| Equilibrium current, $I_0$ | 1 A |

The equilibrium relation eliminates the need to specify $k_m/m$ independently in the linearized model.

## 2. Jacobian Linearization

Define the nonlinear state vector as position and velocity, with current as the control input:

$$\mathbf{z}=\begin{bmatrix}x\\\dot{x}\end{bmatrix},\qquad u=i$$

$$\dot{\mathbf{z}}=f(\mathbf{z},u)=\begin{bmatrix}z_2\\g-\dfrac{k_m u^2}{m z_1^2}\end{bmatrix}$$

A first-order Taylor expansion around the equilibrium gives

$$\delta\dot{\mathbf{z}}=A\delta\mathbf{z}+B\delta u$$

where

$$\delta\mathbf{z}=\begin{bmatrix}x-X_0\\\dot{x}\end{bmatrix},\qquad \delta u=i-I_0$$

The system matrices are calculated from the Jacobians:

$$A=\left.\frac{\partial f}{\partial\mathbf{z}}\right|_{eq},\qquad B=\left.\frac{\partial f}{\partial u}\right|_{eq}$$

Substituting the equilibrium condition yields

$$A=\begin{bmatrix}0&1\\2g/X_0&0\end{bmatrix},\qquad B=\begin{bmatrix}0\\-2g/I_0\end{bmatrix}$$

The sensor measures position deviation only:

$$\delta y=C\delta\mathbf{z}+D\delta u$$

## 3. Linearized State-Space Model

For the selected operating point:

$$A=\begin{bmatrix}0&1\\392.4&0\end{bmatrix},\qquad B=\begin{bmatrix}0\\-19.62\end{bmatrix}$$

$$C=\begin{bmatrix}1&0\end{bmatrix},\qquad D=0$$

| State / signal | Physical meaning |
|---|---|
| $\delta z_1$ | Position deviation from equilibrium (m) |
| $\delta z_2$ | Velocity deviation (m/s) |
| $\delta u$ | Current deviation from equilibrium (A) |
| $\delta y$ | Measured position deviation (m) |

## 4. Open-Loop Stability Analysis

The eigenvalues of $A$ are

$$\lambda(A)=\{+19.81,\;-19.81\}\;\mathrm{s}^{-1}\quad\text{(approximately)}$$

Because one eigenvalue lies in the right half of the complex plane, the linearized open-loop system is unstable. A small position deviation can grow rather than return to the hovering equilibrium.

## 5. Controllability and Observability

For a two-state system, the controllability and observability matrices are

$$\mathcal{C}=[B\quad AB]=\begin{bmatrix}0&-19.62\\-19.62&0\end{bmatrix}$$

$$\mathcal{O}=\begin{bmatrix}C\\CA\end{bmatrix}=\begin{bmatrix}1&0\\0&1\end{bmatrix}$$

| Analysis | Result | Interpretation |
|---|---:|---|
| Controllability rank | 2 | All states are controllable through the current input |
| Observability rank | 2 | Both states are observable from the position output |

The full-rank controllability matrix permits arbitrary closed-loop pole placement for the linearized model. Observability establishes that velocity can theoretically be reconstructed from position measurements with an appropriate observer; it does not mean velocity is measured directly.

## 6. Full-State Feedback Control

The control law is

$$\delta u=-K\delta\mathbf{z},\qquad K=\begin{bmatrix}k_1&k_2\end{bmatrix}$$

Substituting this law into the state-space equation gives

$$\delta\dot{\mathbf{z}}=(A-BK)\delta\mathbf{z}$$

Let $a=392.4$ and $b=-19.62$. The closed-loop characteristic polynomial is

$$\det(sI-(A-BK))=s^2+bk_2s+bk_1-a$$

For desired poles $p_1$ and $p_2$, matching this polynomial to $(s-p_1)(s-p_2)$ gives the analytical feedback gains:

$$k_1=\frac{a+p_1p_2}{b},\qquad k_2=-\frac{p_1+p_2}{b}$$

Selecting poles with negative real parts makes the linearized closed-loop system asymptotically stable. The final numerical gains and pole locations should be read from the project simulation rather than assumed from an illustrative pole selection.

```mermaid
flowchart LR
    X[State deviation] --> K[State feedback -K]
    K --> U[Current deviation]
    U --> P[Linearized MagLev plant]
    P --> X
    P --> Y[Position output]
```

The simulated full-state controller assumes access to both position and velocity. A practical position-only implementation would require a state observer or another method of estimating velocity.

## 7. Python Simulation and Validation

The numerical workflow uses Python rather than MATLAB. NumPy is used for matrix calculations and eigenvalue/rank analysis, SciPy for numerical ODE integration, and Matplotlib for response visualization.

The open-loop and closed-loop systems are represented by separate differential equations:

$$\delta\dot{\mathbf{z}}_{OL}=A\delta\mathbf{z}_{OL}$$

$$\delta\dot{\mathbf{z}}_{CL}=(A-BK)\delta\mathbf{z}_{CL}$$

Both systems are evaluated under the same initial position deviation, with no initial velocity.

| Simulation setting | Value |
|---|---:|
| Initial position deviation | 0.001 m (1 mm) |
| Initial velocity deviation | 0 m/s |
| Simulation interval | 0–0.5 s |
| Evaluation points | 1000 |

Core numerical integration pattern from the project:

```python
import numpy as np
from scipy.integrate import solve_ivp

# A and A_cl are calculated during model and controller design.

def open_loop_system(t, delta_x):
    return A @ delta_x


def closed_loop_system(t, delta_x):
    return A_cl @ delta_x


delta_x_initial = np.array([0.001, 0.0])
t_start, t_end = 0.0, 0.5
time = np.linspace(t_start, t_end, 1000)

open_loop_response = solve_ivp(
    open_loop_system, [t_start, t_end], delta_x_initial, t_eval=time
)

closed_loop_response = solve_ivp(
    closed_loop_system, [t_start, t_end], delta_x_initial, t_eval=time
)
```

The simulation compares position and velocity responses for identical initial conditions. This is an initial-condition response test, not a reference step-tracking or external-disturbance rejection experiment.

## 8. Results

| Validation | Result |
|---|---|
| Nonlinear model and equilibrium | Derived |
| Jacobian linearization | Completed |
| Open-loop eigenvalue analysis | Unstable: one positive eigenvalue |
| Controllability | Full rank (2) |
| Observability | Full rank (2) |
| State-feedback design | Analytical pole-placement gains derived |
| Closed-loop simulation | Stabilizing feedback evaluated against the open-loop response |

The project demonstrates how state feedback can stabilize the inherently unstable linearized MagLev dynamics. The comparison is based on simulation around the selected equilibrium point; it does not establish global nonlinear stability or physical hardware performance.

## Development Environment

- Python 3
- NumPy — matrix operations, eigenvalues, rank calculation
- SciPy — numerical integration with `solve_ivp`
- Matplotlib — response plots

Install the core dependencies:

```bash
python -m pip install numpy scipy matplotlib
```

## Engineering Takeaways

- Derived a nonlinear model from physical forces rather than starting with a predefined transfer function.
- Used Jacobian linearization to connect nonlinear dynamics to a continuous-time state-space representation.
- Verified system properties before designing the controller.
- Calculated feedback gains analytically through characteristic-polynomial matching.
- Used numerical simulation to compare open-loop and closed-loop behavior under identical initial conditions.

## Future Development

- Compare the linearized model with the original nonlinear dynamics near and away from equilibrium.
- Design a state observer for position-only sensing.
- Evaluate actuator current limits, sensor noise, and external disturbances.
- Explore discrete-time controller implementation on an embedded target.
- Apply similar modeling and feedback-control techniques to robotic balancing, drone hovering, and future Explorer Car stabilization experiments.

These are proposed extensions, not completed implementations.
