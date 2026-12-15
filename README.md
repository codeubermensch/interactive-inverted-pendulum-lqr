# Interactive Inverted Pendulum Stabilisation using LQR | MATLAB

**An interactive exploration of optimal control, state-space modelling and nonlinear dynamics.**

What happens when you try to balance a stick on a moving cart? The pendulum naturally falls, and simply keeping the cart stationary cannot stabilise it.

In this project, I developed an interactive MATLAB simulation that uses a **Linear Quadratic Regulator (LQR)** to stabilise an inverted pendulum mounted on a cart.

Instead of just watching a controller work, you can experiment with its design: change the weighting matrices `Q` and `R`, apply external disturbances, and observe how the cart moves to keep the pendulum upright.

---

## 1. See It in Action

### Simulation Demonstration

<!-- Replace VIDEO_ID with your actual YouTube video ID -->

[![Watch the interactive LQR simulation](https://img.youtube.com/vi/S7dHUZ1nU7w/hqdefault.jpg)](https://www.youtube.com/watch?v=S7dHUZ1nU7w)

*Click the thumbnail to watch the complete simulation.*

### Three Stages of Stabilisation

The simulation demonstrates three different operating conditions:

<table>
  <tr>
    <td align="center"><b>1. Unstable</b></td>
    <td align="center"><b>2. Stabilising</b></td>
    <td align="center"><b>3. Stable</b></td>
  </tr>
  <tr>
    <td><img src="Media/unstable.png" width="100%" alt="Unstable pendulum"/></td>
    <td><img src="Media/stabilising.png" width="100%" alt="Pendulum stabilising"/></td>
    <td><img src="Media/stable.png" width="100%" alt="Stable pendulum"/></td>
  </tr>
  <tr>
    <td align="center">Controller OFF</td>
    <td align="center">LQR feedback active</td>
    <td align="center">Upright position maintained</td>
  </tr>
</table>

---

## 2. What Are We Trying to Control?

An inverted pendulum is inherently unstable. When placed upright on a cart, even a small angular displacement causes it to move away from its equilibrium position.

The challenge is to control the horizontal movement of the cart so that the pendulum remains upright.

**The interesting part:** The cart does not simply stay at the centre. It continuously moves in response to the pendulum's position and motion.

If the pendulum begins leaning, the controller moves the cart to help bring the pendulum back towards its upright equilibrium. This is the fundamental idea behind balancing an inverted pendulum.

### System Parameters

| Parameter | Symbol | Value |
|---|---|---:|
| Cart mass | M | 1 kg |
| Pendulum mass | m | 0.2 kg |
| Pendulum length | l | 0.5 m |
| Gravitational acceleration | g | 10 m/s² |
| Cart friction coefficient | b | 0 N·s/m |

The upright position is defined as θ = 0.

---

## 3. State-Space Modelling

The system is represented using four state variables:

| State | Physical meaning | Unit |
|---|---|---|
| x₁ | Cart position | m |
| x₂ | Cart velocity | m/s |
| x₃ | Pendulum angle from upright | rad |
| x₄ | Pendulum angular velocity | rad/s |

The state-space representation is:

$$
\dot{X} = AX + Bu
$$

$$
Y = CX + Du
$$

where:

- `X` represents the four system states.
- `u` is the horizontal force applied to the cart.
- `A` describes the system dynamics.
- `B` describes how the input force affects the states.
- `C` selects the measured outputs.
- `D` represents direct input-to-output transmission.

The implemented model uses:

$$
A =
\begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & -b/M & -mg/M & 0 \\
0 & 0 & 0 & 1 \\
0 & b/(Ml) & (M+m)g/(Ml) & 0
\end{bmatrix}
$$

$$
B =
\begin{bmatrix}
0 \\
1/M \\
0 \\
-1/(Ml)
\end{bmatrix}
$$

The output matrix selects cart position and pendulum angle:

$$
C =
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 0 & 1 & 0
\end{bmatrix}
$$

This model is used for controller design and system analysis.

---

## 4. Designing the LQR Controller

The Linear Quadratic Regulator (LQR) is an optimal state-feedback control technique.

Rather than manually deciding the controller gains, LQR calculates an appropriate feedback gain matrix `K` by minimising a quadratic cost function.

$$
J = \int_0^\infty \left(X^T Q X + u^T R u\right)\,dt
$$

The resulting feedback control law is:

$$
u = -KX
$$

For this project, cart-position tracking is also incorporated. The controller uses the position error relative to the desired cart position:

$$
u = -K
\begin{bmatrix}
x-x_{\mathrm{ref}}\\
\dot{x}\\
\theta\\
\dot{\theta}
\end{bmatrix}
$$

### Understanding Q and R

This is where the interactive part of the project becomes interesting.

The weighting matrix `Q` is defined as:

$$
Q =
\begin{bmatrix}
q_1 & 0 & 0 & 0 \\
0 & q_2 & 0 & 0 \\
0 & 0 & q_3 & 0 \\
0 & 0 & 0 & q_4
\end{bmatrix}
$$

Each diagonal element determines how strongly the controller penalises a particular state.

| Weight | What it penalises |
|---|---|
| q₁ | Cart position error |
| q₂ | Cart velocity |
| q₃ | Pendulum angular deviation |
| q₄ | Pendulum angular velocity |

`R` determines how much the controller penalises control effort, i.e. the force applied to the cart.

**What happens when you change them?**

- Increase q₃: The controller places greater importance on reducing pendulum angular deviation.
- Increase q₁: The controller places greater importance on keeping the cart near its reference position.
- Increase q₂: The controller penalises excessive cart velocity.
- Increase q₄: The controller penalises excessive pendulum angular velocity.
- Increase R: The controller becomes more conservative about applying control force.

These weights influence the balance between stabilisation performance and control effort. Their effects are coupled, so changing one weight does not necessarily produce an isolated change in behaviour.

### Experiment with Different Q and R Values

Try these configurations directly in the simulation:

| Configuration | Q = diag(q₁,q₂,q₃,q₄) | R |
|---|---|---:|
| Initial weak settings | (0.01, 0.01, 0.01, 0.01) | 100 |
| Equal state weighting | (1, 1, 1, 1) | 100 |
| Greater angle emphasis | (10, 1, 100, 1) | 1 |

Observe the change in cart motion, pendulum angle and stabilisation response.

These are example tuning configurations, not guaranteed optimal settings.

---

## 5. How the Simulation Works

One important aspect of this implementation is that the controller design and simulated plant use two different mathematical models.

**1. Linearised model for LQR design**

The state-space matrices are used to calculate the optimal feedback gain:

```matlab
[K, ~, E] = lqr(A, B, Q, R);
```

Here, `K` is the feedback gain matrix and `E` contains the closed-loop eigenvalues.

**2. Nonlinear model for simulation**

The actual simulated cart-pendulum dynamics are represented using nonlinear equations involving sine and cosine terms.

The equations are numerically integrated using the fourth-order Runge-Kutta (RK4) method.

This allows us to investigate how a controller designed using a linear approximation behaves when applied to a nonlinear simulated plant.

**3. Feedback and disturbance response**

At each simulation step:

1. The current state vector is obtained.
2. The controller calculates the required cart force.
3. An external disturbance, if applied, is added to the control input.
4. The total force is limited by the actuator saturation.
5. The nonlinear equations are integrated to update the system states.
6. The animation and plots are refreshed.

The simulation uses a maximum control force of ±30 N. The push buttons apply an additional brief external force of ±8 N for 0.1 seconds.

---

## 6. Interactive Features

The MATLAB graphical interface allows users to experiment with the controller without modifying the source code.

| Feature | Function |
|---|---|
| Q and R input fields | Modify LQR weighting parameters |
| APPLY LQR | Recalculate gains and activate feedback |
| Controller OFF | Disable feedback and observe open-loop behaviour |
| Push ← / Push → | Apply external disturbances |
| Reset | Restart the simulation |
| Target x | Set the desired cart position |
| Pendulum angle plot | Observe angular response over time |
| Cart position plot | Monitor horizontal cart movement |
| Live status | Display whether the system is stabilising, balanced or failing |

The plots and animation update continuously, allowing the relationship between controller tuning and physical system behaviour to be observed together.

---

## 7. Additional System Analysis

Along with the interactive simulation, the program performs several control-systems analyses in the MATLAB Command Window.

- **Eigenvalue analysis:** Examines the open-loop system's stability.
- **Transfer functions:** Derives cart-position/force and pendulum-angle/force transfer functions.
- **Controllability:** Evaluates whether the system states can be controlled through the cart force input.
- **Observability:** Evaluates whether the selected outputs contain sufficient information to reconstruct the states.
- **Closed-loop pole analysis:** Examines the eigenvalues of the controlled system matrix, A − BK.

These analyses help connect the theoretical concepts of control systems with the behaviour observed in the simulation.

---

## 8. How to Run the Project

### Requirements

- MATLAB
- Control System Toolbox

The toolbox is required for functions such as `lqr`, `ss2tf`, `tf`, `minreal`, `ctrb` and `obsv`.

### Run Instructions

1. Download or clone this repository.
2. Open MATLAB and navigate to the project root directory.
3. Add the code folder to the MATLAB path:

```matlab
addpath('code')
```

4. Run:

```matlab
inverted_pendulum_lqr
```

5. The Command Window displays the state-space analysis.
6. The interactive simulation window opens.

### Suggested First Experiment

1. Run the program and observe the pendulum with the controller OFF.
2. Enter new Q and R values.
3. Click APPLY LQR.
4. Observe how the cart moves to stabilise the pendulum.
5. Use Push ← or Push → to apply an external disturbance.
6. Observe how the controller responds.
7. Change the weights again and compare the behaviour.

---

## 9. Concepts Explored

- State-space modelling
- Linearisation of nonlinear systems
- Open-loop and closed-loop stability
- Eigenvalue analysis
- Controllability and observability
- Transfer function representation
- Linear Quadratic Regulator (LQR)
- Algebraic Riccati equation
- State-feedback control
- Nonlinear system dynamics
- Fourth-order Runge-Kutta integration
- Control effort and disturbance response

## 10. Future Improvements

- Visualise control force against time.
- Automatically compare different Q and R configurations.
- Calculate settling time, overshoot and other performance metrics.
- Compare LQR with PID and pole-placement controllers.
- Investigate the effects of parameter variations and measurement noise.
- Develop a corresponding Simulink implementation.

---

## 11. Repository Structure

```text
interactive-inverted-pendulum-lqr/
│
├── code/
│   └── inverted_pendulum_lqr.m
│
├── Media/
│   ├── unstable.png
│   ├── stabilising.png
│   └── stable.png
│
├── README.md
└── LICENSE
```

## Author

**Maithresh**

Electronics and Instrumentation Engineering

[GitHub Profile](https://github.com/codeubermensch)

---

*Built to make optimal control more intuitive through interactive simulation and experimentation.*
