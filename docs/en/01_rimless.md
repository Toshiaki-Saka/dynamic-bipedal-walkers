# Model 1 — Passive Walking of the Rimless Wheel

## About This Document

This document explains the theoretical background of the C++ implementation included in this repository's `1_Rimless/`, and how it corresponds to the code. The theoretical part is based on the original paper by Fumihiko Asano [1], and this repository's contribution is limited to re-implementing that model in C++ and organizing it into a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For the theoretical foundations such as multibody dynamics, Lagrange equations, and impact theory, we recommend reading [`fundamentals.md`](fundamentals.md) first.

---

## 1. Overview of the Model

The **Rimless Wheel (RW)** is a model in which the rim (outer ring) is removed from a wheel, leaving only the spokes (legs). When placed on a downhill slope, it rolls down guided by its gravitational potential, and that motion corresponds to "walking." As the minimal model of **passive dynamic walking**, in which the system walks using gravity alone without any actuators, it serves as the theoretical starting point of bipedal walking robot research.

The model treated in this document is the **8-spoke rimless wheel** shown in Fig. 1 of Ref. [1]. The angle between adjacent leg frames is $`\alpha = 2\pi/n = \pi/4`$ [rad] ($`n = 8`$).

![Model diagram of the rimless wheel](../figures/model_asano.png)

Ref. [1] clearly formulates, in terms of a "transition function of the state error," the fact that passive walking of this rimless wheel is always asymptotically stable, and further derives the conditions for finite-settling gait generation when the wheel is actuated (an ankle torque is added). This repository's implementation corresponds to the numerical reproduction of that passive-walking part.

---

## 2. Original Paper

**[1] Fumihiko Asano** (2013): "Stability Principle Underlying Passive and Active Dynamic Gaits of the Rimless Wheel and Its Application to Finite-Settling-Time Gait Generation," *Journal of the Robotics Society of Japan*, **31**(4), 435-445.
DOI: <https://doi.org/10.7210/jrsj.31.435>
JAIST Repository: <https://hdl.handle.net/10119/11545>

Unless otherwise noted, the equations, figures, and notation in this document follow [1].

---

## 3. Generalized Coordinates and Equations of Motion

### 3.1 Equations of Motion for the Stance Phase ([1] §2.1)

The motion during the stance phase is a **single-degree-of-freedom** motion described by the support-leg spoke angle $`\theta`$ alone. In paper [1], the derivation starts from the nonlinear equation of motion

$$
m l^{2}\ddot{\theta} - m g l \sin\theta = 0 \qquad (1)
$$

(Ref. [1], Eq. (1)). Here $`m`$ is the spoke mass, $`l`$ is the leg length, and $`g`$ is the gravitational acceleration.

Linearizing this around $`\theta = \dot{\theta} = 0`$ yields

$$
\ddot{\theta} = \omega^{2} \theta, \qquad \omega := \sqrt{\dfrac{g}{l}} \qquad (2)
$$

(Ref. [1], Eq. (2)). This has the same form as the equation of a linear pendulum but with the opposite sign, indicating that the equilibrium point $`\theta = 0`$ is an **unstable** point (an inverted point).

### 3.2 State-Space Representation

Taking the state vector as $`x = [\theta, \dot{\theta}]^{\top}`$, the linearized model can be written as

$$
\dfrac{d}{dt} \begin{bmatrix} \theta  \cr  \dot{\theta} \end{bmatrix} = \begin{bmatrix} 0 & 1  \cr  \omega^{2} & 0 \end{bmatrix} \begin{bmatrix} \theta  \cr  \dot{\theta} \end{bmatrix} \qquad (3)
$$

The analytical solution of this linear system takes the form

$$
\theta(t) = A_{1}\cosh(\omega t) + A_{2}\sinh(\omega t) \qquad (4)
$$

representing a motion expressed by hyperbolic functions (Ref. [1], around Eqs. (4)–(6)).

### 3.3 This Repository's Implementation

In this repository's `1_Rimless/`, we **directly** numerically integrate **Eq. (1) before linearization**. Whereas the state vector in [1] was $`\theta`$ alone (because [1] dealt with linearization), here it is extended to handle planar motion:

```
q = [x, z, θ, ẋ, ż, θ̇]ᵀ  (6-dimensional)
```

where $`x, z`$ are the planar position of the hub contact point. Using the floor constraint ($`J\ddot{q} = 0`$), we rewrite the equation into the form

$$
M(q)\thinspace \ddot{q} = J^{\top}\lambda - h(q,\dot{q})
$$

and then eliminate the Lagrange multiplier $`\lambda`$ before numerically integrating. See the code-correspondence table in §6 for details.

---

## 4. Impact Equations — How to Connect One Step to the Next

### 4.1 Impact Equations ([1] §3.1)

As the stance phase proceeds and the tip of the next spoke touches the slope, the motion switches discontinuously. In Ref. [1] §3.1, this impact is treated as a **perfectly inelastic collision**, and from the law of conservation of momentum the angular-velocity map

$$
\dot{\theta}^{+}_{i} = \nu\thinspace \dot{\theta}^{-}_{i}, \qquad \nu := \dfrac{I + m l^{2} \cos(2\alpha)}{I + m l^{2}} \qquad (5)
$$

is derived. Here $`\nu`$ is the angular-velocity attenuation ratio due to the impact ($`0 < \nu < 1`$), the superscript $`(-)`$ denotes just before impact, and $`(+)`$ just after impact. $`I`$ is the moment of inertia of the leg frame (in [1] it is defined about the leg tip).

For $`n = 8`$ ($`\alpha = \pi/4`$), $`\nu`$ is a constant in the range $`0 < \nu < 1`$.

### 4.2 Transition Function of the State Error — Stance Phase

The core of Ref. [1] is the analysis of the **transition function** that expresses how the angular-velocity error $`\Delta\dot{\theta}`$ from the steady walking (limit cycle) changes step by step.

For a small deviation $`\Delta\dot{\theta}`$ in angular velocity from the steady orbit, the state-error transition during the stance phase is described by the following first-order transformation (Ref. [1], §3):

$$
\Delta\dot{\theta}^{-}_{i+1}\bigl|_{\text{just before end of stance}} = \bar{Q}\thinspace \Delta\dot{\theta}^{+}_{i}\bigl|_{\text{just after start of stance}}, \qquad \bar{Q} := \cosh(\omega T^{\ast}) - \nu\thinspace \sinh(\omega T^{\ast}) \qquad (7)
$$

Here $`T^{*}`$ is the stance period of the steady walking. Ref. [1] further shows that this can be reorganized into a form that does not contain $`T^{*}`$ explicitly, and ultimately shows that $`\bar{Q}`$ can be expressed as an **angular-velocity ratio** (the ratio of the angular velocities just after and just before impact in steady walking):

$$
\bar{Q} = \dfrac{\dot{\theta}^{+}_{\mathrm{eq}}}{\dot{\theta}^{-}_{\mathrm{eq}}} \qquad (7')
$$

(Ref. [1], around Eq. (24)).

### 4.3 Transition Function of the State Error — Impact Phase

From the impact equation (5), the error-transition coefficient in the impact phase is obtained analytically as

$$
\bar{R} := \cos\alpha = \dfrac{\dot{\theta}^{+}_{\mathrm{eq}}}{\dot{\theta}^{-}_{\mathrm{eq}}}
$$

For $`n = 8`$ ($`\alpha = \pi/4`$), $`\bar{R} = \cos(\pi/4) \approx 0.707`$.

The error transition over an entire step (stance phase + impact) can be described as

$$
\Delta\dot{\theta}^{-}_{i+1} = \underbrace{\bar{Q}\thinspace \bar{R}}_{\text{per-step transition coefficient}}\thinspace \Delta\dot{\theta}^{-}_{i} \qquad (8)
$$

and Ref. [1] showed that this product equals the **linearization of the Poincaré map**.

### 4.4 Poincaré Map and Proof of Asymptotic Stability

One of the most important conclusions of Ref. [1] is that **the multiplier of the Poincaré map of the passive rimless wheel is $`\cos^{2}\alpha`$** (Ref. [1], Eq. (29)):

$$
\bar{Q}\thinspace \bar{R} = \cos^{2}\alpha \qquad (9)
$$

For $`n = 8`$ ($`\alpha = \pi/4`$), $`\cos^{2}(\pi/4) = 1/2 < 1`$, and this **guarantees asymptotic stability for arbitrary parameters and initial conditions**.

The intuitive reason the rimless wheel can walk passively in a stable manner can be explained by the fact that the energy (the angular-velocity error) is necessarily reduced by a factor of 1/2 at every step.

### 4.5 Mechanical Energy

Approximating the mechanical energy by a quadratic form around the equilibrium point of the steady walking, we can write

$$
E(x) = P_{\max} + \dfrac{1}{2} x^{\top} W_{0}\thinspace  x, \qquad W_{0} = \mathrm{diag}(-mgl,\thickspace  ml^{2}) \qquad (10)
$$

(Ref. [1], §3.2). Here $`x = [\theta, \dot{\theta}]^{\top}`$ is the state vector, and $`P_{\max} = mgl`$ is the maximum potential at the turning point. This energy function is used in the stability analysis of the passive walking.

### 4.6 Summary of Asymptotic Stability

If $`|\bar{Q}\thinspace \bar{R}| < 1`$ holds, the gait is asymptotically stable. Since this always holds for the passive RW, the system **converges to a period-1 limit-cycle gait regardless of the initial conditions**.

---

## 5. Numerical Solution Method

In this repository, the continuous-time equations of motion above are numerically integrated by the following procedure.

### 5.1 Numerical Integration of the Stance Phase

The stance-phase equation of motion $`M(q)\ddot{q} = J^\top\lambda - h(q,\dot{q})`$ is reorganized into a form solved for $`\ddot{q}`$ by eliminating the Lagrange multiplier $`\lambda`$, and is numerically integrated with Dormand-Prince RK45 (adaptive step).

### 5.2 Collision Detection

The instant at which the tip of the swing-leg spoke touches the slope is detected as a geometric zero-crossing condition. Specifically, we detect the instant at which the relative angle of the next leg with respect to the current support leg reaches $`2\alpha`$.

### 5.3 Swapping the Legs

Once a collision is detected, the angular velocity is updated by the impact equation (5), the support-leg spoke is swapped for the next spoke, and the integration returns to the stance phase. Repeating this traces out the limit-cycle gait.

---

## 6. Correspondence with the Code

The file structure of this repository's `1_Rimless/` and its correspondence with the theory above.

| Theoretical item | Implementation file | Function / group of functions |
|---|---|---|
| Physical parameters ($`m, l, I, \alpha, \phi, g`$) | `parameter.hpp` | `constexpr` constants in `namespace rw` |
| State vector $`[x, z, \theta, \dot{x}, \dot{z}, \dot{\theta}]`$ | `parameter.hpp` | `using State = Eigen::Matrix<double, 6, 1>` |
| Inertia matrix $`M(q)`$ | `dynamics.hpp` | `makeM(const State& q)` |
| Bias term $`h(q, \dot{q})`$ | `dynamics.hpp` | `makeH(const State& q)` |
| Right-hand side of the stance-phase ODE | `dynamics.hpp` | `rimless(double t, const State& q)` |
| Collision detection (zero-crossing) | `dynamics.hpp` | `detectCollision(...)` |
| Impact equations (leg swap) | `change_leg.hpp` | `changeLeg(State& q)` |
| Main loop (integration + impact) | `main.cpp` | `main()` |

### 6.1 Main Parameters (`parameter.hpp`)

| Symbol | Name in code | Default | Unit | Meaning |
|---|---|---|---|---|
| $`m`$ | `m` | 1.0 | kg | Spoke mass |
| $`l`$ | `L` | 1.0 | m | Leg length |
| $`I`$ | `I0` | 1.0 | kg·m² | Moment of inertia of the leg frame |
| $`\alpha`$ | `alph` | $`\pi/4`$ | rad | Half-angle between adjacent legs (corresponds to $`n = 8`$) |
| $`\phi`$ | `phi` | 0.1 | rad | Slope inclination angle |
| $`g`$ | `g` | 9.81 | m/s² | Gravitational acceleration |
| $`T_{\text{end}}`$ | `tend` | 15.0 | s | Simulation end time |
| $`\Delta t_{\text{out}}`$ | `tdiv` | 1.0e-5 | s | Output sampling interval |
| rtol | `ode_rtol` | 1.0e-3 | — | ODE relative tolerance |
| atol | `ode_atol` | 1.0e-6 | — | ODE absolute tolerance |

### 6.2 Speeding Up the Numerical Integration

This repository adopts **Eigen** for linear-algebra operations and an **adaptive-step implementation of Dormand-Prince (DOPRI5, RK45)** for numerical integration. This allows large steps to be taken in intervals where the state changes slowly, such as during the stance phase, and fine steps to preserve accuracy in intervals where the change is abrupt, such as just before an impact, executing the whole simulation quickly.

---

## 7. Building and Running

### 7.1 Build

```bash
cd 1_Rimless
cmake -S . -B build
cmake --build build
```

### 7.2 Run

```bash
./build/rimless_wheel
```

When run, the simulation results are output to `result.csv`. Each column is the time and the components of the state vector ($`x, z, \theta, \dot{x}, \dot{z}, \dot{\theta}`$).

### 7.3 Visualization

Running

```bash
python3 analyze.py
```

reads `result.csv` and generates the walking trajectory and an animation.

---

## 8. Changing Parameters

To change the simulation conditions, rewrite the constants in `parameter.hpp` and rebuild.

**To change the slope inclination**

```cpp
constexpr double phi = 0.15;  // 0.1 rad → 0.15 rad (a steeper slope)
```

As the slope steepens, the angular velocity just before impact increases, and the step length and walking speed grow. If it is made extremely steep, the angular velocity after impact may reverse, making walking impossible.

**To change the number of legs**

```cpp
constexpr double alph = std::numbers::pi / 6.0;  // corresponds to n = 6 (6 legs)
```

Changing $`n`$ changes the shape of the limit cycle.

**To change the initial conditions**

Edit the return value of the `makeQ0()` function inside `parameter.hpp`.

---

## 9. Example Results

Running this implementation with the default parameters ($`\phi = 0.1`$ rad, $`n = 8`$), it passes through an initial transient and converges to a fixed-period limit-cycle gait. The `fig/` directory contains representative plots of this.

### 9.1 Walking Snapshot

![Walking snapshot of the rimless wheel](../figures/rimless.png)

It depicts the spokes touching down one after another on the slope as the wheel rolls down. One can visually confirm that each spoke is arranged at equal intervals ($`\alpha = \pi/4`$, $`n = 8`$) and that the wheel advances with a constant step length through the swapping of the support leg.

### 9.2 Phase Plane and Time Series

![Phase-plane plot](../figures/PhaseDiagram.png)

A closed curve is drawn in the $`(\theta, \dot{\theta})`$ phase plane. If the initial transient orbit is seen winding into a fixed closed curve, it can be read as convergence to the limit cycle. This is a visual manifestation of the fact that the passive rimless wheel has an asymptotically stable period-1 gait.

![Time series of the angle](../figures/AngularPosition.png)

![Time series of the angular velocity](../figures/AngularVelocity.png)

The time series of the angle $`\theta`$ and the angular velocity $`\dot{\theta}`$ periodically repeat smooth changes during the stance phase and discontinuous jumps at impact (attenuation of the angular velocity). One can observe the amplitude settling to a fixed value within a few steps and reaching steady walking.

### 9.3 Correspondence with the Paper's Theoretical Prediction

Ref. [1] shows that the multiplier of the Poincaré map of the passive rimless wheel is $`\bar{Q}\cdot\bar{R} = \cos^{2}\alpha`$ (which is $`1/2 < 1`$ for $`n = 8`$), and that asymptotic stability is guaranteed for arbitrary parameters and initial conditions (§4.4 of this document). These simulation results are consistent with that prediction:

- After an initial transient, the system converges to a fixed limit cycle (the winding into a closed curve in the phase plane)
- The angular-velocity error shrinks at every step, reaching steady walking within a few steps
- After convergence, a period-1 gait with a fixed period and fixed step length persists

---

## 10. Extension to the Active Rimless Wheel ([1] §4–5)

Building on the stability analysis of the passive RW, Ref. [1] develops the discussion toward gait control in the **actuated** case (adding an ankle torque).

### 10.1 Active RW with Ankle Torque

Adding an ankle torque $`u`$ makes the equation of motion

$$
ml^{2}\ddot{\theta} - mgl\sin\theta = u \qquad (11)
$$

Linearizing gives

$$
\ddot{\theta} = \omega^{2}\theta + \dfrac{u}{ml^{2}}
$$

### 10.2 Finite-Settling (Deadbeat) Gait

As a target, we consider a **finite-settling (deadbeat)** gait in which the state error becomes zero within a finite number of steps. The deadbeat condition is equal to the per-step transition coefficient becoming zero,

$$
\bar{Q} = 0 \qquad (12)
$$

and if this holds, the error becomes zero in a single step (Ref. [1], §4).

The input satisfying this condition is given by an "accelerate → decelerate" type control law (Ref. [1], Eq. (40)):

1. First half of stance: apply torque to accelerate until the angular velocity reaches the target value $`\dot{\theta}^{-}_{\mathrm{eq}}`$
2. Second half of stance: decelerate with a torque of the same magnitude

### 10.3 Underactuated RW with a Reaction Wheel

Ref. [1] further treats an underactuated RW equipped with a **reaction wheel** (inertia $`\hat{I}`$) at the middle of each spoke. Because the reaction-wheel torque is an internal force, a finite-settling gait can be realized by designing a discrete-time state feedback $`F`$ (Ref. [1], §5). However, this extension is not included in this repository's C++ implementation.

---

## 11. Contribution of This Implementation

This repository's `1_Rimless/` is a C++ implementation of the rimless wheel model of Ref. [1]. **The theory, model, and analytical results all belong to Fumihiko Asano, the original author of Ref. [1].** This repository's contribution is limited to the following points.

- Implementing the equations of Ref. [1] in C++20
- Integrating the stance phase as a single-degree-of-freedom ODE and implementing collision detection that detects, via a zero-crossing test, the instant at which the relative angle of adjacent spokes reaches $`2\alpha`$
- Linear-algebra operations with Eigen
- Fast, high-accuracy numerical integration with Dormand-Prince RK45 (adaptive step)

The intent is that you can build on this code to advance research derived from the rimless wheel (actuation, finite-settling gait generation, walking on uneven terrain, etc.). For hints on extending it, see [`extending.md`](extending.md).

---

## 11. References

[1] **Fumihiko Asano** (2013): "Stability Principle Underlying Passive and Active Dynamic Gaits of the Rimless Wheel and Its Application to Finite-Settling-Time Gait Generation," *Journal of the Robotics Society of Japan*, **31**(4), 435-445.
DOI: <https://doi.org/10.7210/jrsj.31.435>

All references cited in this repository are compiled in [`references.md`](references.md).
