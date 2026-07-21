# Model 4 — Dynamic Walking of an Underactuated Biped with Dynamic Vibration Absorbers

## About This Document

This document explains the theoretical background of the C++ implementation contained in this repository's `4_Underactuated_DVA/`, along with its correspondence to the code. The theoretical part is based on the master's thesis of Yukihiro Akutsu [4]. The contribution of this repository is limited to re-implementing that model in C++ and organizing it into a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For the theoretical foundations such as multibody dynamics, the Lagrange equations, and impact theory, we recommend reading [`fundamentals.md`](fundamentals.md) first.

---

## 1. Model Overview

This model is an underactuated biped in which a **dynamic vibration absorber (DVA)** is incorporated into each leg of a compass biped. A dynamic vibration absorber is a mechanical element consisting of a mass, a spring, and a damper; it translates in the direction parallel to the leg and rotates together with the leg. The goal is to realize the advantages of both a rigid leg and a visco-elastic leg within a single leg frame.

![Compass biped with dynamic vibration absorbers](../figures/model_akutsu.png)

The core contributions of reference [4] are the following three points:

1. A proposal for a leg frame that achieves both the speed performance of a rigid leg and the rough-terrain adaptation capability of a visco-elastic leg
2. A method for suppressing the **bifurcation phenomenon** that occurs when the damper constant is small, using input-output linearization control
3. An analysis of the adaptation capability for climbing over steps and walking over continuous rough terrain

"Underactuated" refers to a control scheme that generates a gait with fewer actuators than the number of degrees of freedom of the system (6 DOF). In this model, control input is available only in the translational direction of the dynamic vibration absorbers.

---

## 2. Original Paper

**[4] Yukihiro Akutsu** (2014): "Research on Fast and Robust Gait Generation for a Biped Robot with Dynamic Vibration Absorbers in the Legs," JAIST Master's Thesis.
JAIST Repository: <https://hdl.handle.net/10119/12016>

The equations and notation in this document follow [4].

---

## 3. Generalized Coordinates and Equations of Motion

### 3.1 Generalized Coordinates

In reference [4], a 6-dimensional vector is adopted as the generalized coordinates:

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 & l_{w1} & l_{w2} \end{bmatrix}^{\top}
$$

The meaning of each component is as follows:

| Symbol | Meaning |
|---|---|
| x, z | Position of the stance-leg tip |
| θ₁ | Absolute angle of Leg 1 (stance leg) |
| θ₂ | Absolute angle of Leg 2 (swing leg) |
| l_{w1} | Translational displacement of the dynamic vibration absorber of Leg 1 |
| l_{w2} | Translational displacement of the dynamic vibration absorber of Leg 2 |

With the addition of the dynamic vibration absorber displacements l_{w1}, l_{w2}, the model becomes 6-dimensional, having two more degrees of freedom than the Saka model (4-dimensional).

### 3.2 Assumptions Regarding the Dynamic Vibration Absorbers

Reference [4] makes the following assumptions about the dynamic vibration absorbers:

1. **Composition**: Consists of a mass, a spring, and a damper
2. **Motion**: Translates only in the direction parallel to the leg and simultaneously rotates together with the leg
3. **Rest position**: Modeled so that, at rest, the equilibrium position between the dynamic vibration absorber mass and the spring coincides with the center of mass of the leg
4. **Mechanical lock**: The dynamic vibration absorber can be mechanically constrained (locked), and when locked its mass coincides with the mass of the leg link

With these assumptions, a leg frame with a dynamic vibration absorber can be handled in the implementation in the same way in both the locked and unlocked modes.

### 3.3 Equations of Motion

From the Lagrange equations, the equations of motion for the stance phase are obtained as:

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) + K(q,\dot{q}) = J(q)^{\top}\lambda \qquad (4.1)
$$

Compared with the Saka model (2.1) and the Oshima model (5.1), the distinctive feature of this model is that **a term $`K(q,\dot{q})`$, which collects the spring and damper forces of the dynamic vibration absorbers, is added to the left-hand side**.

The inertia matrix $`M(q)`$ is a 6×6 symmetric matrix, structured by adding rows and columns for the left and right dynamic vibration absorber displacements l_{w1} and l_{w2} to Saka's compass type (4×4). The components corresponding to the dynamic vibration absorbers represent the inertial coupling between the rotational motion of the leg and the translational motion of the dynamic vibration absorber.

### 3.4 The Spring-Damper Force Term $`K(q,\dot{q})`$

The spring force of the dynamic vibration absorber is proportional to the displacement, and the damper force is proportional to the velocity. With spring constant k and damper constant c, the spring-damper force of Leg i appears in $`K(q,\dot{q})`$ in the form:

$$
K_i = k (l_{wi} - l_{0}) + c\thinspace \dot{l}_{wi}
$$

(where $`l_0`$ is the natural length). **This visco-elastic action is the source that gives the leg its visco-elastic behavior.**

### 3.5 Equilibrium Condition of the Dynamic Vibration Absorber at Rest

In reference [4], the design is such that at rest ($`\ddot{q} = 0`$, $`\dot{q} = 0`$) the equilibrium position of the dynamic vibration absorber mass coincides with the center of mass of the leg. As a result, when the dynamic vibration absorber is locked, the behavior is equivalent to that of an ordinary rigid leg (the Saka model) ([4] §2).

---

## 4. Elimination of Constraint Forces and Numerical Integration

From the holonomic constraint with the ground surface, the velocity constraint $`J\dot{q} = 0`$ is obtained. Combining this with the equations of motion (4.1), the undetermined multiplier $`\lambda`$ is eliminated and the system is rearranged into a numerically integrable form solved for $`\ddot{q}`$.

When the dynamic vibration absorbers are locked, a condition fixing l_{w1} and l_{w2} is added to the velocity constraints, so the Jacobian matrix J switches to a different form. As a result, when locked the behavior becomes the same as that of an ordinary rigid leg. The structure allows comparing the effect of the dynamic vibration absorbers by toggling the lock on and off.

---

## 5. Control Input — Input-Output Linearization

### 5.1 Passive Walking Analysis — Walking Speed and Spring-Damper Characteristics ([4] §2)

Reference [4] first analyzes the effect of the dynamic vibration absorber in passive walking, varying the spring constant k and the damper constant c. The main results are as follows:

- With the dynamic vibration absorber (unlocked), **higher walking speeds are obtained for a larger number of combinations of spring and damper values** than with the locked (rigid-leg) case
- The spring constant at which the walking speed peaks is **around k ≈ 200–300 N/m** (for any of c = 10, 20, 30 Ns/m)
- Mechanism of the speed improvement: the dynamic vibration absorber vibrates in anti-phase with the vertical motion of the leg mass, **flattening the trajectory of the overall center of mass (CoM) horizontally**. This allows the robot to move forward more efficiently

### 5.2 Passive Walking Analysis — Bifurcation Phenomenon ([4] §3)

**When the damper constant c is small**, a "bifurcation phenomenon" was observed in which the nature of the gait changes suddenly at a certain critical value:

| Damper constant c | Gait |
|---|---|
| Large (sufficient) | Stable period-1 limit cycle |
| Medium | Period-2 limit cycle (the step length alternates from step to step) |
| Small | Multi-period → chaotic gait |

The mechanism of the bifurcation is that an under-damped dynamic vibration absorber accumulates energy at each impact and converges to a state in which one step differs in character from the next. Increasing the damper avoids the bifurcation, but that forfeits the advantage of the dynamic vibration absorber's flexibility. Therefore, input-output linearization control is introduced.

### 5.2 The Three Stages of Control

In reference [4], by applying a control input to the dynamic vibration absorber during the stance phase, the dynamical influence from the robot body on the dynamic vibration absorber is canceled, suppressing the bifurcation phenomenon. The control law consists of the following three stages.

#### ① Input-Output Linearization

Taking the translational displacement $`l_w`$ of the dynamic vibration absorber as the output and differentiating it twice yields the form:

$$
\ddot{l}_{w} = a(q)\thinspace u - b(q,\dot{q}) \qquad (4.2)
$$

Here $`a(q)`$ and $`b(q, \dot{q})`$ are functions that depend on the state of the system.

Choosing the control input as

$$
u = a(q)^{-1}\left(v + b(q,\dot{q})\right)
$$

so that "$`\ddot{y} = v`$", the complex nonlinear system is transformed into a simple **double integrator** given by $`\ddot{y} = v`$. This is input-output linearization.

#### ② Cancellation of the Influence

Through this linearization, the dynamical influence that the motion of the robot body exerts on the dynamic vibration absorber during the stance phase can be canceled. The dynamic vibration absorber can then be moved as desired, decoupled from the body's motion.

#### ③ PD Control

The virtual input v is provided in PD form.

$$
v = -K_{p}(\theta - \theta_{d}) - K_{d}\thinspace \dot{\theta} \qquad (4.3)
$$

A restoring torque proportional to the deviation from the target displacement θ_d (K_p) and proportional to the velocity (K_d) is generated, converging the dynamic vibration absorber to the desired state.

---

## 6. Impact Equations and Swapping of State Variables

### 6.1 Perfectly Inelastic Impact Model

At the instant the swing leg makes a perfectly inelastic impact with the ground, the impact equation

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_{I}(q)^{\top}\lambda_{I}
$$

is solved to obtain the velocity $`\dot{q}^+`$ immediately after impact.

### 6.2 Swapping of State Variables

At each impact, Leg 1 (stance leg) and Leg 2 (swing leg) are swapped. In addition to the leg angles and angular velocities, **the displacements and velocities of each leg's dynamic vibration absorber are also exchanged at the same time**, and these become the initial values for the next step. This is a process specific to Model 4, absent from the Saka and Oshima models.

### 6.3 Judgment of Whether Walking Succeeds

If the ground reaction force on the stance leg becomes negative, the robot is regarded as having lifted off, and the run is terminated as a failed walk. The run is likewise terminated if the displacement of the dynamic vibration absorber exceeds the allowable range.

---

## 7. Level-Ground Walking and Walking Efficiency ([4] §4)

In reference [4] §4, to realize effective walking on level ground, a semicircular foot (radius R) and a hip-joint torque u (hip motor) are introduced.

### 7.1 Design of the Swing-Leg Trajectory

The target trajectory of the swing-leg hip-joint angle is designed with a **fifth-order polynomial**. Determining the polynomial coefficients from the six boundary conditions (the angles and angular velocities at the start and end) yields a smooth swing-leg swing trajectory.

### 7.2 Evaluation Metric for Walking Efficiency — CoT

The **Cost of Transport (CoT)** is used as the metric for walking efficiency:

$$
\text{CoT} = \dfrac{P_{\text{avg}}}{M_{\text{total}}\thinspace g\thinspace v_{\text{avg}}}
$$

Here P_avg is the average power consumption, M_total is the total mass, and v_avg is the average walking speed.

With the dynamic vibration absorber (unlocked), it is confirmed that **both an improvement in walking speed and a reduction in CoT** are achieved compared with the locked (rigid-leg) case ([4] §4).

## 8. Adaptation to Rough Terrain ([4] §5)

In reference [4] §5, it is shown that the true value of the leg frame with dynamic vibration absorbers is demonstrated in **walking over rough terrain**.

### 8.1 The Concept of the Potential Barrier

To climb over a step, the center of mass (CoM) must exceed a certain height at the mid-stance point. This "hill of energy to be overcome" is called the **Potential Barrier (PB)**.

The smaller the PB, the lower the initial energy needed to climb over a step.

### 8.2 Climbing Over a Single Step

The dynamic vibration absorber cancels the vertical motion of the leg mass in anti-phase, and **the overall center-of-mass trajectory is flattened horizontally**. This effectively lowers the PB, allowing the robot to climb over higher steps than the locked (rigid-leg) case ([4] §5.1).

### 8.3 Walking Over Continuous Rough Terrain

Averaged over 100 trials on continuous rough terrain where the step heights follow a Gaussian distribution, it is shown that the case with the dynamic vibration absorber has **more trials reaching the step limit value** (long-distance walking succeeds in more trials) than the locked case ([4] §5.2).

---

## 9. Correspondence with the Code

This is the correspondence between the theory and the file structure of this repository's `4_Underactuated_DVA/`.

| Theoretical item | Implementation file | Function / group of functions |
|---|---|---|
| Physical parameters | `src/parameters.hpp` | Various `constexpr` constants |
| State vector (12-dimensional, 6 positions + 6 velocities) | `src/parameters.hpp` | State type definition |
| Inertia matrix $`M(q)`$ — 6×6 | `src/dynamics.cpp` | Inertia matrix construction function |
| Bias term $`h(q,\dot{q})`$ | `src/dynamics.cpp` | Nonlinear term function |
| Spring-damper term $`K(q,\dot{q})`$ | `src/dynamics.cpp` | Spring-damper force function |
| Right-hand side of the stance-phase ODE | `src/dynamics.cpp` | Main function |
| Collision detection and leg swapping | `src/dynamics.cpp` | Impact handling function |
| Numerical integrator (DOPRI5) | `src/ode45.hpp`, `src/ode45.cpp` | RK45 adaptive step |
| Main loop | `src/main.cpp` | `main()` |

### 9.1 Main Parameters (`src/parameters.hpp`)

| Symbol | Meaning |
|---|---|
| m_l | Leg mass |
| m_w | Dynamic vibration absorber mass |
| m_H | Concentrated hip mass |
| L | Leg length |
| k | Spring constant |
| c | Damper constant |
| K_p, K_d | PD control gains |
| φ | Slope inclination angle (or step profile in the case of rough-terrain analysis) |
| g | Gravitational acceleration |

### 9.2 Acceleration of the Numerical Integration

For linear algebra operations we use **Eigen**, and for numerical integration we provide a custom implementation of the **Dormand-Prince RK45 (DOPRI5, adaptive step)** in `ode45.hpp` / `ode45.cpp`. The spring-damper system of the dynamic vibration absorber has relatively high stiffness, and since intervals requiring fine steps from the adaptive stepping coexist with intervals where coarse steps suffice, the benefit of adaptive stepping is large.

---

## 10. Build and Run

```bash
cd 4_Underactuated_DVA
cmake -S . -B build
cmake --build build
./build/dva_semicircular
```

The sources are organized under the `src/` directory.

---

## 11. Changing Parameters

Edit the constants in `src/parameters.hpp` and rebuild.

**Changing the damper constant c**: Increasing it suppresses the bifurcation phenomenon, but the flexibility of the dynamic vibration absorber is lost. In §3 of reference [4], the range of c over which bifurcation occurs is analyzed.

**Changing the PD gains**: Increasing K_p and K_d speeds up convergence to the target posture, but making them excessive causes oscillation or divergence.

**Locking/unlocking the dynamic vibration absorber**: Locking the dynamic vibration absorber produces behavior equivalent to a rigid leg, while unlocking it produces visco-elastic-leg-like behavior. The comparison between the two is the core of the research.

**Changing the step profile**: When performing rough-terrain analysis, edit the function representing the shape of the ground.

---

## 12. Example Results

With the default parameters, the input-output linearization control suppresses the bifurcation and the system converges to a period-1 walk. The `data/` directory contains its time-series and phase-plane plots.

### 12.1 Time Series of the State Variables

![Time series of the state variables (θ₁, θ₂, θ̇₁, θ̇₂, X, Z)](../figures/compare.png)

Six subplots depict the time series of the absolute angles θ₁ and θ₂ of both legs, the angular velocities θ̇₁ and θ̇₂, the horizontal position X, and the vertical position Z. The qualitative observations that can be read off are as follows:

- θ₁, θ₂ and θ̇₁, θ̇₂ exhibit periodic oscillations, with the amplitude settling to a constant value (convergence to a limit cycle)
- The horizontal position X increases monotonically, showing that the robot walks forward
- The vertical position Z remains at the order of numerical zero, indicating that the ground constraint is numerically satisfied

### 12.2 Phase Plane

![Phase-plane plot](../figures/phase_plane.png)

A closed curve is drawn on the phase plane, confirming that after an initial transient the trajectory converges to a fixed cycle. This is a visual manifestation of the fact that the input-output linearization control suppresses the bifurcation and a stable period-1 gait is obtained.

### 12.3 Correspondence with the Theoretical Predictions of the Paper

Reference [4] shows that an underactuated biped with dynamic vibration absorbers can suppress the bifurcation phenomenon through input-output linearization control and generate a stable gait. These simulation results are consistent with this prediction:

- The angles and angular velocities oscillate periodically and converge to a limit cycle
- The monotonic increase of the horizontal position X shows that forward walking is established
- The vertical position Z is kept near zero, indicating that the ground constraint is satisfied

Note that if the dynamic vibration absorber is unlocked and the damper constant is made small, period-2 and multi-period walking may appear, which corresponds to the bifurcation phenomenon discussed in reference [4]. If a step profile is set, one can also observe the flattening effect of the overall center-of-mass trajectory by the dynamic vibration absorber and the difference in traversal performance from the rigid-leg mode (when locked).

---

## 12. Contribution of This Implementation

This repository's `4_Underactuated_DVA/` is a C++ implementation of the model of the underactuated biped with dynamic vibration absorbers from reference [4]. **The theory, the model, and the analysis results belong to Yukihiro Akutsu, the author of reference [4].** In the implementation, the spring-damper term $`K(q,\dot{q})`$ of the dynamic vibration absorbers is incorporated into the 6-DOF equations of motion, the structure switches the Jacobian matrix according to whether the dynamic vibration absorbers are locked or unlocked, and the control law based on input-output linearization is combined with a custom-implemented DOPRI5 integrator (`ode45.hpp` / `ode45.cpp`). The contribution of this repository is limited to transcribing that model into C++ and organizing it into a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For research directions building on this code (stair-climbing control, more complex rough-terrain adaptation, the introduction of robust control, etc.), see [`extending.md`](extending.md).

---

## 13. References

[4] **Yukihiro Akutsu** (2014): "Research on Fast and Robust Gait Generation for a Biped Robot with Dynamic Vibration Absorbers in the Legs," JAIST Master's Thesis.
<https://hdl.handle.net/10119/12016>

All references cited in this repository are compiled in [`references.md`](references.md).
