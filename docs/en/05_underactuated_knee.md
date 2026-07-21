# Model 5 — Dynamic Walking of an Underactuated Biped with Knee Joints

## About This Document

This document explains the theoretical background of the C++ implementation contained in `5_Underactuated_Knee/` of this repository, along with its correspondence to the code. The theoretical part is based on the master's thesis by Masataka Oshima [3]. The contribution of this repository is limited to re-implementing that model in C++ and preparing it as a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For the theoretical foundations such as multibody dynamics, Lagrange equations, and impact theory, we recommend reading [`fundamentals.md`](fundamentals.md) first.

---

## 1. Overview of the Model

This model is an underactuated biped with a knee joint in each leg. Whereas the compass biped of the Saka model had stick-like legs, in this model each leg is split into a thigh link and a shank link, with a knee joint between them.

![Underactuated biped with knee joints](../figures/model_ohshima.png)

The core contributions of reference [3] are the following three points.

1. **Analysis of dynamic walking including the double-support phase (DLS)**: Showed that the double-support phase, conventionally treated as instantaneous, has a **finite duration** in an underactuated biped model with knee joints.
2. **Method for determining state transitions**: Established a method that uses the sign of the undetermined multipliers (the impulse of the constraint forces) generated at impact to determine whether the next phase is the single-support phase (SLS) or the double-support phase (DLS).
3. **Control system design**: Achieved gait generation on level ground by switching among three phases: free joint → constant torque → output PD control.

"Underactuated" refers to a control scheme that generates a gait using fewer actuators than the degrees of freedom of the system. In this model, control torque is applied only to the knee joints; the hip joint and the swing-leg tip are not driven.

---

## 2. Original Paper

**[3] Masataka Oshima** (2013): "Dynamic Walking Analysis of an Underactuated Biped that Generates a Double-Support Phase, and a Study on Falling," JAIST Master's Thesis.
JAIST Repository: <https://hdl.handle.net/10119/11305>

The equations and notation in this document follow [3].

---

## 3. Generalized Coordinates and Equations of Motion

### 3.1 Generalized Coordinates

In reference [3], a 5-dimensional vector is adopted as the generalized coordinates:

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 & \theta_3 \end{bmatrix}^{\top}
$$

The meaning of each component is as follows (see [3] §2).

| Symbol | Meaning |
|---|---|
| x, z | Position of the tip of Leg 1 |
| θ₁ | Absolute angle of Leg 1 (inclination from the vertical) |
| θ₂ | Relative knee angle of Leg 1 |
| θ₃ | Relative knee angle of Leg 2 |

Because the hip joint angle is determined dependently from the relationship between $`\theta_1`$ and the absolute angle of Leg 2, the number of independent generalized coordinates is five.

### 3.2 Equations of Motion ([3] §2)

From the Lagrange equations, the equations of motion in the stance phase are obtained as

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^{\top}\lambda \qquad (5.1)
$$

The decisive difference from the passive walking models (Saka models 2.1, 3.1) is that **a driving torque term $`S\thinspace u`$ is added on the right-hand side**.

The meaning of each term:

| Term | Meaning |
|---|---|
| $`M(q)\thinspace \ddot{q}`$ | Inertia term. The 5×5 inertia matrix M(q) multiplied by the acceleration |
| $`h(q, \dot{q})`$ | Nonlinear term combining the Coriolis force, centrifugal force, and gravity |
| $`S\thinspace u`$ | Knee joint torque term. S is the input selection matrix, u is the control torque (2-dimensional: u₁, u₂) |
| $`J(q)^{\top}\lambda`$ | The holonomic constraint force with the ground surface. λ is the undetermined multiplier |

The inertia matrix M(q) is a 5×5 symmetric matrix, having the structure of the Saka compass biped (4×4) with one additional row and column for the knee joint θ₃. The off-diagonal components represent the inertial coupling that the motions of Leg 1, Leg 2, and each knee joint exert on one another; because of this coupling, the knee torque propagates throughout the whole system and can produce a gait even under underactuation.

### 3.3 Elimination of the Undetermined Multiplier λ

By combining the equations of motion (5.1) with the time derivative of the velocity constraint $`J\dot{q} = 0`$, the undetermined multiplier $`\lambda`$ is eliminated. Using the projection matrix

$$
Y(q) = I_{5} - J^{\top}(J M^{-1} J^{\top})^{-1} J M^{-1}
$$

the equations of motion are rearranged into a numerically integrable form

$$
M(q)\thinspace \ddot{q} = Y(q)\thinspace (S u - h) - J^{\top}(J M^{-1} J^{\top})^{-1}\dot{J}\thinspace \dot{q}
$$

in which the acceleration $`\ddot{q}`$ is determined solely from the driving torque $`u`$ and the current state $`(q, \dot{q})`$.

The projection matrix Y(q) represents the operation of "projecting the motion only onto directions that satisfy the constraints," which makes it unnecessary to handle the constraint force λ explicitly.

---

## 4. Three Phases Including Double Support

In reference [3] §3, the walking motion of this model is composed of the following three phases.

| Phase | State | Degrees of freedom |
|---|---|---|
| Impact phase | The instant the front leg strikes the ground surface. Treated as an inelastic impact | 0 |
| Double-support phase (DLS) | Motion with both legs in contact with the ground | 1 |
| Single-support phase (SLS) | Free motion under single-leg support | 3 |

### 4.1 Double-Support-Phase Jacobian J_DLS (4×5)

Since both legs are simultaneously in contact with the ground surface and each foot is subject to a rolling constraint, four velocity constraint equations are derived ([3] §3). Collecting these in matrix form gives the **4×5 J_DLS**:

$$
J_{\mathrm{DLS}} = \begin{bmatrix} \text{front-foot rolling constraint (x direction)}  \cr \text{front-foot rolling constraint (z direction)}  \cr \text{rear-foot rolling constraint (x direction)}  \cr \text{rear-foot rolling constraint (z direction)} \end{bmatrix} \in \mathbb{R}^{4 \times 5}
$$

The specific components of each row are derived from the condition that the velocity of the semicircular-foot contact point of the front leg and the rear leg respectively is zero (see the detailed calculations in [3] §2-3).

### 4.2 Single-Support-Phase Jacobian J_SLS (2×5)

In the state where only the support leg (front leg) is in contact with the ground, there are two constraint equations, giving the **2×5 J_SLS**:

$$
J_{\mathrm{SLS}} = \begin{bmatrix} \text{support-leg rolling constraint (x direction)}  \cr \text{support-leg rolling constraint (z direction)} \end{bmatrix} \in \mathbb{R}^{2 \times 5}
$$

### 4.3 DLS→SLS Transition Condition

During the double-support phase, the ground reaction force of the rear leg (the component $`\lambda_4`$ of the Lagrange multiplier) is monitored:

- **$`\lambda_4 \geq 0`$**: The rear leg receives a positive reaction force from the ground, and double support continues.
- **$`\lambda_4 < 0`$**: The rear leg is about to lift off the ground surface, so the transition DLS → SLS occurs.

In reference [3], this sign determination is used to establish a method that automatically decides the phase switching ([3] §3).

---

## 5. Impact Equations and Determination of State Transitions

### 5.1 Inelastic Impact Model

The instant of impact is described by the inelastic impact model

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_{I}(q)^{\top}\lambda_{I}
$$

and the velocity immediately after impact $`\dot{q}^+`$ is obtained by solving this equation.

### 5.2 Determining State Transitions from the Sign of the Undetermined Multipliers ([3] §3-4)

One of the important contributions of reference [3] is a **method that determines which phase the system transitions to next by looking at the sign of each component of the constraint force (the undetermined multiplier vector) generated at impact**. Specifically, when the undetermined multiplier vector is decomposed as

$$
\lambda_{I} = \begin{bmatrix} \lambda_{I1}  \cr  \lambda_{I2} \end{bmatrix}
$$

the following determination holds:

- **Both components positive**: Transition to a non-instantaneous double-support motion (the rear leg does not immediately leave the ground).
- **One component negative**: Because the unilateral constraint does not hold, the rear leg leaves the ground in zero time and the system transitions instantaneously to single support.

This makes it possible to handle complex phase switching with a unified mathematical criterion.

---

## 6. Control Input — Three Control Phases

In reference [3] §4, after the system is determined to have transitioned to the double-support phase, the gait is generated by applying the knee joint torque while switching among **three control phases**.

### 6.1 Control Phase I: Free Joint

Immediately after impact (t = 0). No torque is applied to the hip or knee joints, which are treated as free joints. The double-support phase continues as free motion.

### 6.2 Control Phase II: Constant Torque Application

At t = T₁, a constant torque is applied to both knees to lift off the rear leg. To make the shank swing up substantially, u₁, u₂ > 0 is used.

### 6.3 Control Phase III: Output PD Control ([3] §4-5)

From t = T₂, **output PD control** of both knees is started to settle the system to the target posture. Since directly applying PD control to an underactuated system is difficult, the system is first transformed into a tractable form by **input-output linearization**.

#### Procedure of Input-Output Linearization

**Step 1**: Define the output vector.

$$
y := \begin{bmatrix} \theta_{2}  \cr  \theta_{3} \end{bmatrix} = S^{\top} q
$$

This extracts the joint angles of both knees as the output.

**Step 2**: Computing the second derivative of the output yields the form

$$
\ddot{y} = A(q)\thinspace u - B(q,\dot{q}) \qquad (5.2)
$$

Here

$$
A(q) := S^{\top} M^{-1} Y S
$$

**Step 3**: Choosing the control input as

$$
u = A(q)^{-1}\left(v + B(q,\dot{q})\right)
$$

so that "ÿ = v," the complex nonlinear system turns into the simple **double integrator** ÿ = v. This is input-output linearization.

**Step 4**: The virtual input v is given by PD control.

$$
v = -K_{D}\thinspace \dot{y} + K_{P}(y_{d} - y) \qquad (5.3)
$$

The target output y_d is given as the target angles of both knees:

$$
y_{d} = \begin{bmatrix} \theta_{2d}  \cr  \theta_{3d} \end{bmatrix} = \begin{bmatrix} -\beta  \cr  \beta \end{bmatrix}
$$

(see [3] §4). To ensure sufficient convergence before the next impact, the gains K_P, K_D are set large.

### 6.4 Design Parameters

The switching times T₁ and T₂, the torque values u₁ and u₂ of control phase II, the gains K_P and K_D of control phase III, and the target angle β are the design parameters that determine the duration of the double-support phase and the manner of swinging up the rear leg. Reference [3] also provides numerical examples of these.

---

## 7. Correspondence with the Code

The following is the correspondence between the file structure of `5_Underactuated_Knee/` in this repository and the theory.

| Theoretical item | Implementation file | Function / function group |
|---|---|---|
| Physical parameters and control gains | `parameter.hpp` | `namespace` constants |
| State vector | `parameter.hpp` | `State` type |
| Inertia matrix M(q) — 5×5 | `get_M.hpp` | `makeM(...)` |
| Nonlinear term $`h(q, \dot{q})`$ | `get_h.hpp` | `makeH(...)` |
| Various Jacobian matrices J_DLS, J_SLS | `jacobians.hpp` | Jacobian generation functions |
| Velocity update of stance phase SLS | `get_v.hpp` | Single-support-phase function |
| Velocity update of stance phase DLS | `get_v2.hpp` | Double-support-phase function |
| ODE right-hand side of the stance phase | `dynamics.hpp` | `dynamics(double t, const State& q)` |
| Impact equations and state transition determination (DLS) | `change_DLS.hpp` | `change_DLS(...)` |
| Control input (three-phase switching) | `dynamics.hpp` or a dedicated function | Control law function |
| Main loop | `main.cpp` | `main()` |

### 7.1 Main Parameters (`parameter.hpp`)

| Symbol | Meaning |
|---|---|
| m | Leg mass |
| m_H | Concentrated mass of the hip |
| L₁, L₂ | Lengths of the thigh and shank |
| R | Radius of the semicircular foot |
| K_P, K_D | PD control gains |
| T₁, T₂ | Control phase switching times |
| u₁, u₂ | Constant torque values of control phase II |
| β | Target knee angle |
| φ | Slope inclination angle (0 in level-ground analysis) |
| g | Gravitational acceleration |

### 7.2 Output Files

- `result.csv` — Time and state vector
- `input.csv` — Time series of the control torque
- `lambda.csv` — Undetermined multipliers at impact (the basis for state transition determination)

### 7.3 Speeding Up the Numerical Integration

**Eigen** is used for linear algebra operations, and **Dormand-Prince RK45 (adaptive step)** is used for numerical integration. Because the Jacobian matrix changes when switching between the double-support phase and the single-support phase, the design switches the right-hand-side function of the integrator according to each phase.

---

## 8. Build and Run

```bash
cd 5_Underactuated_Knee
cmake -S . -B build
cmake --build build
./build/walking_robot
```

Visualization:

```bash
python3 analyze.py
```

---

## 9. Changing the Parameters

Edit the constants in `parameter.hpp` and rebuild.

**Adjusting the control gains K_P, K_D**: The gains must be set large so that the system sufficiently converges to the target posture before the next impact. However, making them too large tends to cause the numerical integration to diverge.

**Adjusting the switching times T₁, T₂**: Making T₁ earlier causes the rear leg to swing up sooner. Making T₂ earlier allows more time for the PD settling. It is safe to start from the numerical examples in reference [3] and adjust gradually.

**Changing the target knee angle β**: Increasing it lengthens the stride, but if it is too large the swing leg strikes the ground and walking becomes impossible.

**Slope φ**: You can start from level ground (φ = 0) and extend to gentle slopes, uphill climbing, and so on.

---

## 10. A Study of the Falling Mechanism ([3] §5)

In reference [3] §5, the falling mechanism of elderly people is studied using the **state error transition function** of this model.

### 10.1 State Error Transition and Limit-Cycle Stability

By computing the transition matrix (the linearization of the Poincaré map) that expresses how the state error Δx from steady walking changes with each step, the stability of the gait can be quantified:

$$
\Delta x_{i+1} = \Phi\thinspace \Delta x_{i}
$$

If the absolute values of all eigenvalues of the matrix Φ are less than 1, the gait is asymptotically stable.

### 10.2 Conditions Leading to Falling

In reference [3], the boundary conditions at which the gait transitions from stable to unstable are analyzed while varying the knee joint torque and body-type parameters. In particular:

- **Insufficient knee torque**: Because the swing-up of the swing leg is insufficient, the swing leg catches on the ground.
- **A study of an elderly model**: Simulates situations in which the control torques u₁, u₂ are limited due to reduced muscle strength.

It was thus shown that the mechanism of "trip-type falling" can be explained dynamically ([3] §5).

## 11. Example Results

With the default parameters, the cycle impact → double-support phase (free joint → constant torque → PD control) → single-support phase → next impact is repeated, converging to limit-cycle walking. Looking at `input.csv`, one can confirm the step-like application of constant torque in control phase II and the smooth torque variation from PD control in control phase III. Looking at `lambda.csv`, one can see that the sign of the undetermined multipliers at impact is consistently positive, indicating a transition to the double-support phase.

### 11.1 Walking Snapshot

![Walking snapshot of the underactuated biped with knee joints](../figures/walking3.png)

This is a snapshot with the robot postures at fixed time intervals overlaid. The qualitative observations that can be read from it are as follows:

- Dynamic walking on level ground (φ = 0) is established.
- The leg tips have a semicircular-foot shape and advance while rolling about the contact point.
- The knee joint is bent and extended on the swing-leg side, and the swing-leg tip is swung out so as not to catch on the ground.
- As a result of the three-phase switching control (free joint → constant torque → PD control), a gait that advances with a constant stride is formed.

### 11.2 Correspondence with the Theoretical Predictions of the Paper

Reference [3] shows that an underactuated biped with knee joints can generate dynamic walking on level ground through three-phase control switching. The results of this simulation are consistent with that prediction:

- Stable limit-cycle walking on level ground is established.
- The clearance of the swing leg secured by bending and extending the knee joint can be observed.
- The undetermined multipliers at impact keep a positive sign, and the phase configuration is exactly as theoretically predicted, namely a transition to the double-support phase.

---

## 12. Contribution of This Implementation

`5_Underactuated_Knee/` in this repository is a C++ implementation of the underactuated biped dynamic walking model of reference [3]. **The theory, model, and analysis results are attributed to Masataka Oshima, the author of reference [3].** In terms of implementation, for a 5-degree-of-freedom system it switches the Jacobian matrix and the integration right-hand side between the single-support phase (SLS) and the double-support phase (DLS), implements the three-phase control of free joint → constant torque → output PD control, and outputs the results to CSV. The contribution of this repository is limited to transcribing that model into C++ and preparing it as a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For research directions built on top of this code (stair climbing, more complex control laws, adaptation to uneven terrain, etc.), see [`extending.md`](extending.md).

---

## 13. References

[3] **Masataka Oshima** (2013): "Dynamic Walking Analysis of an Underactuated Biped that Generates a Double-Support Phase, and a Study on Falling," JAIST Master's Thesis.
<https://hdl.handle.net/10119/11305>

All references cited in this repository are compiled in [`references.md`](references.md).
