# Interactive Inverted Pendulum Stabilisation using LQR | MATLAB

An interactive MATLAB simulation of an **inverted pendulum mounted on a cart**, demonstrating Linear Quadratic Regulator (LQR) control, state-space modelling, and closed-loop stabilisation.

The simulation allows users to modify the LQR weighting matrices `Q` and `R` in real time, observe their effect on system behaviour, apply external disturbances, and understand how feedback control keeps an inherently unstable system balanced.

## Project Demonstration

The simulation starts with the controller switched OFF, allowing the pendulum to fall. Users can then design and apply an LQR controller directly through the graphical interface.

### Interactive Simulation

**[Watch the LQR stabilisation demonstration](media/lqr-demonstration.mp4)**

### System Behaviour

The following snapshots illustrate the different stages of the simulation.

| Unstable | Stabilising | Stable |
|:---:|:---:|:---:|
| ![Unstable](media/unstable.jpg) | ![Stabilising](media/stabilising.jpg) | ![Stable](media/stable.jpg) |
| Controller OFF | LQR feedback active | Pendulum balanced |

## Key Features

- **Interactive LQR tuning:** Modify individual state weights in the `Q` matrix and control effort weight `R` through the graphical interface.
- **Real-time controller updates:** Apply new LQR gains without restarting the simulation.
- **External disturbance testing:** Push the cart left or right and observe how the controller responds.
- **Live animation:** Visualise cart movement and pendulum dynamics.
- **Real-time plots:** Monitor pendulum angle and cart position against time.
- **State-space analysis:** Calculate and display system matrices, eigenvalues, and state equations.
- **Stability analysis:** Examine open-loop eigenvalues and closed-loop poles.
- **Controllability and observability:** Evaluate the system using the controllability and observability matrices.
- **Transfer function analysis:** Obtain cart-position and pendulum-angle transfer functions.

## System Modelling

The inverted pendulum is modelled using four state variables:

| State | Description |
|---|---|
| x₁ | Cart position (m) |
| x₂ | Cart velocity (m/s) |
| x₃ | Pendulum angle from upright (rad) |
| x₄ | Pendulum angular velocity (rad/s) |

The system is represented in state-space form:

\[
\dot{x}=Ax+Bu
\]

\[
y=Cx+Du
\]

The model parameters used are:

| Parameter | Value |
|---|---:|
| Cart mass (M) | 1 kg |
| Pendulum mass (m) | 0.2 kg |
| Pendulum length (l) | 0.5 m |
| Gravitational acceleration (g) | 10 m/s² |
| Cart friction (b) | 0 N·s/m |

The upright pendulum position is considered the equilibrium position, with θ = 0.

## LQR Controller Design

The Linear Quadratic Regulator determines the feedback gain matrix `K` by minimising the quadratic cost function:

\[
J=\int_0^\infty (x^TQx+u^TRu)\,dt
\]

The control input is:

\[
u=-Kx
\]

For cart-position tracking, the implemented feedback law is:

\[
u=-K
\begin{bmatrix}
x-x_{\mathrm{ref}}\\
\dot{x}\\
\theta\\
\dot{\theta}
\end{bmatrix}
\]

### Understanding Q and R

The weighting matrix is defined as:

\[
Q=\operatorname{diag}(q_1,q_2,q_3,q_4)
\]

Each diagonal element determines the relative penalty assigned to a state:

- **q₁:** Cart position error.
- **q₂:** Cart velocity.
- **q₃:** Pendulum angular deviation.
- **q₄:** Pendulum angular velocity.

`R` determines the penalty on control effort.

Increasing a state weight makes the controller place greater emphasis on reducing that particular state, while increasing `R` penalises control effort more heavily.

The balance between these weights affects the controller's response, cart movement, and control force.

### Experiment with Different Weights

Try changing the following values in the graphical interface:

| Experiment | q₁ | q₂ | q₃ | q₄ | R |
|---|---:|---:|---:|---:|---:|
| Weak initial controller | 0.01 | 0.01 | 0.01 | 0.01 | 100 |
| Balanced starting point | 1 | 1 | 1 | 1 | 100 |
| Greater emphasis on angle | 10 | 1 | 100 | 1 | 1 |

Observe how the cart responds and how the pendulum angle changes for each configuration.

These are example configurations, not universally optimal tuning values.

## Simulation Architecture

The simulation combines two models:

1. **Linearised state-space model:** Used to calculate the LQR feedback gain through MATLAB's `lqr()` function.
2. **Nonlinear cart-pendulum dynamics:** Used as the simulated plant to demonstrate the controller's behaviour beyond the linear approximation.

The nonlinear equations are numerically integrated using the fourth-order Runge-Kutta (RK4) method.

The simulation also includes a limited control force and external disturbance inputs.

This allows the user to observe how a controller designed using a linear model behaves when applied to a nonlinear simulated system.

## How to Run

### Requirements

- MATLAB
- Control System Toolbox

### Instructions

1. Download or clone this repository.
2. Open MATLAB.
3. Navigate to the downloaded project directory.
4. Run the following command:

```matlab
inverted_pendulum_lqr
```

5. The state-space analysis will appear in the Command Window.
6. The interactive simulation window will open.

### Graphical Interface Controls

| Control | Function |
|---|---|
| APPLY LQR | Calculate and activate the controller using the current Q and R |
| Controller OFF | Disable feedback and observe open-loop behaviour |
| Reset | Reset the simulation to its initial condition |
| Push ← | Apply a brief external force towards the left |
| Push → | Apply a brief external force towards the right |
| Target x | Set the desired cart position |
| Q and R fields | Modify controller weighting parameters |

## Concepts Demonstrated

This project provides a practical way to explore:

- State-space representation of dynamic systems
- Linearisation of nonlinear systems
- Open-loop and closed-loop stability
- Eigenvalue-based stability analysis
- Controllability and observability
- Transfer functions
- Linear Quadratic Regulator (LQR)
- Algebraic Riccati equation
- State-feedback control
- Nonlinear system simulation
- Numerical integration using RK4
- Disturbance rejection and control effort

## Technologies Used

- MATLAB
- Control System Toolbox
- State-space modelling
- Linear Quadratic Regulator
- Numerical simulation (RK4)

## Learning Outcomes

Through this project, I explored how an inherently unstable mechanical system can be stabilised using state-feedback control.

The interactive implementation helped me understand how changing individual state penalties and control effort weights affects the resulting controller, and how the cart must move to maintain the pendulum in its upright position.

The disturbance experiments also provide a visual demonstration of closed-loop feedback and recovery behaviour.

## Future Improvements

- Add an automatic comparison of multiple Q and R configurations.
- Plot the control input and control effort alongside the existing state plots.
- Add performance metrics such as settling time, overshoot, and integrated control effort.
- Compare LQR with PID and pole-placement controllers.
- Add a Simulink implementation for comparison.
- Extend the simulation to include parameter variations and measurement noise.

## Author

**Maithresh**

Electronics and Instrumentation Engineering

GitHub: [codeubermensch](https://github.com/codeubermensch)

---

*An interactive exploration of optimal control, feedback systems, and the fascinating behaviour of an inverted pendulum.*
