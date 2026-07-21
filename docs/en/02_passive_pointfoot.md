# Model 2 — Passive Walking of the Point-Foot Compass Biped

## About This Document

This document explains the theoretical background of the C++ implementation contained in `2_PassiveWalking_Non_Semicircular/` of this repository and how it corresponds to the code. The theoretical portion is based on Chapter 2 of the master's thesis by Toshiaki Saka [2]. The contribution of this repository is limited to re-implementing that model in C++ and building it into a fast simulation using Eigen and the Dormand-Prince RK45 integrator.

For the theoretical foundations such as multibody dynamics, the Lagrange equations, and impact theory, we recommend first reading [`fundamentals.md`](fundamentals.md).

---

## 1. Overview of the Model

The **compass-like biped** is the simplest bipedal walking model, in which two legs are joined at a hip joint. This model uses a "point foot," i.e., the leg tip is treated as a point and neither the radius nor the shape of the sole is taken into account. When placed on a downward slope, the legs swing like pendulums about the hip driven by gravitational potential alone, and a limit-cycle gait emerges.

Whereas Model 1 (the rimless wheel) was a single-degree-of-freedom walking system centered on a single hub, this model has two legs joined at a hip joint, with an independent stance-leg angle and swing-leg angle. This greatly increases the expressive range of the gait, but because a non-slip constraint is assumed, the number of motion degrees of freedom is 2.

![Compass biped (point foot)](../figures/model_saka_non_circular.png)

Chapter 2 of Reference [2] takes as its analysis target a compass biped model that does not include slipping contact (the point foot is fixed to the slope), derives the equations of motion and the impact equations, and numerically confirms the limit cycle of passive walking.

---

## 2. Original Paper

**[2] Toshiaki Saka** (2015): "Three-Degree-of-Freedom Passive Walking of a Compass Biped Considering Slipping Contact at the Support-Leg Contact Point," JAIST Master's Thesis, **Chapter 2**.
JAIST Repository: <https://hdl.handle.net/10119/12924>

The equations, figures, and notation in this document follow Chapter 2 of [2]. Chapter 3 onward of Reference [2] (with slipping contact) is treated in Model 3.

---

## 3. Generalized Coordinates and Equations of Motion

### 3.1 Generalized Coordinates ([2] §2.1.1)

Chapter 2 of Reference [2] adopts a four-dimensional vector as the generalized coordinates of the compass biped:

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 \end{bmatrix}^{\top}
$$

The meaning of each component is as follows.

| Symbol | Meaning |
|---|---|
| x | Horizontal position of the support-leg contact point |
| z | Vertical position of the support-leg contact point |
| θ₁ | Tilt angle of the support leg from vertical |
| θ₂ | Tilt angle of the swing leg from vertical |

However, in the point-foot model the contact point is fixed, so the holonomic constraint $`(\dot{x}, \dot{z}) = (0, 0)`$ is imposed. The effective number of motion degrees of freedom is therefore **2 (namely $`\theta_1, \theta_2`$)**.

### 3.2 Center-of-Mass Coordinates

The center-of-mass position of each link is written out in terms of the generalized coordinates. With leg length L, the distance b of the leg mass from the hip, and the distance a from the foot tip ($`L = a + b`$), the point mass on the support leg, the point mass on the swing leg, and the hip are each expressed as functions of q. For the detailed form of the equations, see [2] §2.1.1.

### 3.3 Equations of Motion ([2] §2.1.1)

Computing the Lagrangian $`L = T - U`$ and substituting it into the Lagrange equations

$$
\dfrac{d}{dt}\dfrac{\partial L}{\partial \dot{q}} - \dfrac{\partial L}{\partial q} = Q
$$

and rearranging, the equations of motion for the stance phase are obtained in the standard form

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = J(q)^{\top}\lambda \qquad (2.1)
$$

Here $`M(q)`$ is the $`4\times4`$ symmetric inertia matrix, $`h(q, \dot{q})`$ is the nonlinear term collecting the centrifugal, Coriolis, and gravitational forces, $`J(q)^\top\lambda`$ is the reaction-force term due to the ground constraint, and $`\lambda`$ is the vector of undetermined multipliers (Lagrange multipliers).

### 3.4 Principal Components of the Inertia Matrix $`M(q)`$ ([2] §2.1.1)

The main off-diagonal components of the inertia matrix $`M(q)`$ are shown below ([2] §2.1.1):

$$
M_{13} = \bigl((m_{H}+m)l + ma\bigr)\cos\theta_1
$$

$$
M_{23} = -\bigl((m_{H}+m)l + ma\bigr)\sin\theta_1
$$

$$
M_{33} = (m_{H}+m)l^{2} + ma^{2}
$$

$$
M_{34} = -mb\thinspace l\cos(\theta_1 - \theta_2)
$$

Here $`a`$ is the distance from the foot tip to the leg mass $`m`$, $`b`$ is the distance from the leg mass to the hip, and $`L = a + b`$. For the complete form of the diagonal components, see [2] §2.1.1.

### 3.5 Constraints

Because in the point-foot model the support-leg contact point is fixed to the slope, the velocity constraint

$$
J\thinspace \dot{q} = 0, \qquad J = \begin{bmatrix} 1 & 0 & 0 & 0  \cr  0 & 1 & 0 & 0 \end{bmatrix}
$$

is imposed. This means "the velocities in the x and z directions are zero," i.e., the contact point does not move.

### 3.6 Elimination of the Constraint Force

Combining the equation of motion (2.1) with the time derivative $`J\ddot{q} = 0`$ of the velocity constraint $`J\dot{q} = 0`$, the undetermined multiplier $`\lambda`$ can be solved explicitly as

$$
\lambda = (J M^{-1} J^{\top})^{-1} J M^{-1} h
$$

Substituting this into (2.1) yields a form solved for the acceleration $`\ddot{q}`$ that is amenable to numerical integration.

---

## 4. Impact Equations — How to Connect One Step

### 4.1 Touchdown Detection ([2] §2.1.2)

The instant at which the swing-leg tip contacts the slope is detected as the zero crossing of the following geometric condition ([2] §2.1.2):

$$
f(\theta_1, \theta_2) := \theta_1 + \theta_2 - 2\phi = 0
$$

An impact is judged to have occurred at the instant this function changes from the negative direction ($`f < 0`$) toward the positive direction (turning to $`f > 0`$, with $`\dot{f} > 0`$). Here `φ` is the slope inclination angle.

### 4.2 Impact Equations

The instant of touchdown is treated as an inelastic impact, and from conservation of momentum the velocity map

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_{I}(q)^{\top}\lambda_{I} \qquad (2.2)
$$

is obtained ([2] §2.1.2). Here the subscript $`(-)`$ denotes just before the impact, $`(+)`$ just after the impact, $`J_I(q)`$ is the Jacobian at impact, and $`\lambda_I`$ is the vector of undetermined multipliers representing the impulse of the impact force.

The impact Jacobian J_I is derived from the position constraint of the tip of the new support leg (the leading leg) ([2] §2.1.2):

$$
J_{I}(q) = \begin{bmatrix} 1 & 0 & L\cos\theta_1 & -L\cos\theta_2  \cr 0 & 1 & -L\sin\theta_1 & L\sin\theta_2 \end{bmatrix}
$$

Here $`L = a + b`$ is the leg length.

Combining with the constraint at impact (the new support leg is fixed to the ground) and eliminating $`\lambda_I`$, the velocity just after impact $`\dot{q}^+`$ is obtained explicitly as

$$
\dot{q}^{+} = \left(I - M^{-1} J_{I}^{\top} (J_{I} M^{-1} J_{I}^{\top})^{-1} J_{I}\right) \dot{q}^{-}
$$

### 4.3 Leg Swapping

After impact, the support leg and swing leg are swapped, and the coordinate system is transformed to one referenced to the new support leg. This completes one step, and we return again to the numerical integration of the stance phase.

### 4.4 Condition for Walking to Occur — Sign Analysis of the Impact Impulses ([2] §3)

Whether "walking can continue (i.e., whether the system can transition to single-support)" just after impact can be judged by the signs of the **impulses** generated at the leading leg and the trailing leg, respectively, at impact. Reference [2] analyzes the signs of these impulses for walking on a gentle slope and derives the condition for walking to occur. This section summarizes those results (final report slides 9 and 10).

#### Expression for the Impact Impulses

The impulse vector $`\lambda_I`$ at impact is obtained from the impact Jacobian $`\hat{J}_I`$ and the pre-impact velocity $`\dot{q}^-`$ as

$$
\lambda_I = -\bigl(\hat{J}_I(q)\thinspace M(q)^{-1}\hat{J}_I(q)^{\top}\bigr)^{-1}\hat{J}_I(q)\thinspace \dot{q}^- = \begin{bmatrix} \lambda_{I1}  \cr  \lambda_{I2} \end{bmatrix}
$$

Rearranging this component by component, it can be written as

$$
\lambda_{I1} = -m l\thinspace (\dot{\theta}_1 + \dot{\theta}_2)\thinspace (1-\beta)^2\thinspace \csc\alpha\thinspace \cos\phi\thickspace \frac{N_1}{2D}
$$

$$
\lambda_{I2} = m l\thinspace (\dot{\theta}_1 + \dot{\theta}_2)\thinspace (1-\beta)^2\thinspace \csc\alpha\thinspace \cos\phi\thickspace \frac{N_2}{D}
$$

([2] §3). Here $`N_1, N_2, D`$ are functions of $`\alpha, \beta, \gamma`$ described below. $`\lambda_{I1}`$ represents the impulse generated at the **trailing leg**, and $`\lambda_{I2}`$ the impulse generated at the **leading leg (the leg that impacts and touches down)**.

The dimensionless parameters are defined by

$$
\alpha := \frac{\theta_1^- - \theta_2^-}{2} = \frac{\theta_2^+ - \theta_1^+}{2} > 0, \qquad \beta := \frac{a}{l}, \qquad \gamma := \frac{m_H}{m}
$$

Here $`\alpha`$ is half the inter-leg opening angle at impact, $`\beta`$ is the ratio of the distance from the foot tip to the leg mass to the leg length, and $`\gamma`$ is the ratio of the hip mass to the leg mass.

#### Condition for Walking to Occur ($`\lambda_1 < 0`$ and $`\lambda_2 > 0`$)

Walking occurs when, from the "double-support" state just after impact in which both legs touch the ground, **the trailing leg instantaneously leaves the ground and the system can transition to single-support**. This transition is determined by the signs of the impulses.

| Case | Sign of impulse | Behavior after impact | Walking |
|---|---|---|---|
| (a) | $`\lambda_{I1} > 0`$ and $`\lambda_{I2} > 0`$ | Both legs push against the ground → **double-support continues** (both slip) | Does not occur |
| (b) | $`\lambda_{I1} < 0`$ and $`\lambda_{I2} > 0`$ | The trailing leg leaves the ground, and support is on the leading leg → **transition to single-support** | Occurs |

The figure below shows the instant of impact and the behavior after impact together with the impulses at the leading and trailing legs. The left is the moment of impact, the right the motion after impact; the top row (a) is continued double-support (walking does not occur), and the bottom row (b) is the transition to single-support (walking occurs). The key to continued walking is that the trailing-leg impulse $`\lambda_{I1}`$ becomes negative (downward = since the ground cannot push the leg downward, the leg lifts off).

![Impulses at the leading and trailing legs at impact, and the branching into double-support / single-support](../figures/saka_impulse_collision.png)

#### Signs in the Region α, β, γ > 0

Because the robot parameters $`\theta_1, \theta_2, l, a, m_H, m`$ never take negative values, $`\alpha, \beta, \gamma`$ are all positive. In this region, Reference [2] shows that whenever walking is possible, **$`\lambda_{I1} < 0`$ and $`\lambda_{I2} > 0`$ always hold**.

The figure below **reproduces this sign relationship in this repository**. The impact impulse $`\lambda_I = -(\hat{J}_I M^{-1} \hat{J}_I^{\top})^{-1} \hat{J}_I \dot{q}^-`$ is evaluated at a representative impact posture against $`\beta, \gamma`$ (with the horizontal axis $`\gamma`$ on a logarithmic scale), using the implementation's inertia matrix $`M(q)`$ (`get_M`). Because the raw impulse [Ns] diverges in proportion to the hip mass $`\gamma`$, the value normalized by the total mass $`(2m+m_H)`$ [m/s] is displayed here. The leading-leg impulse $`\lambda_{I2}`$ is positive over the entire region and the trailing-leg impulse $`\lambda_{I1}`$ is negative over almost the entire region, consistent with the paper's sign condition. ($`\lambda_{I1}`$ becomes only slightly positive in the corner where the hip mass is extremely small, $`\gamma \lesssim 0.03`$, but this is an approximate deviation caused by this figure evaluating all of $`(\beta,\gamma)`$ at a **single representative impact state**. In reality, the gait for each parameter set has its own intrinsic impact posture and velocity, and if the robot is made to walk with the correct initial conditions, $`\lambda_{I1}<0`$ is maintained at that posture.) The figures are generated by `2_PassiveWalking_Non_Semicircular/impulse_sweep.cpp` and `impulse_analysis.py`.

| Trailing-leg impulse $`\lambda_{I1} < 0`$ (negative over almost the entire region) | Leading-leg impulse $`\lambda_{I2} > 0`$ (positive over the entire region) |
|---|---|
| ![Reproduction plot of the trailing-leg impulse λ_I1 (total-mass normalized)](../figures/impulse_lambda1.png) | ![Reproduction plot of the leading-leg impulse λ_I2 (total-mass normalized)](../figures/impulse_lambda2.png) |

> Note: This impulse sign analysis was developed by Reference [2] for walking on a gentle slope (a setting that includes slipping), but the judgment itself—that at impact the trailing leg lifts off and the system transitions to single-support—is a condition for walking to occur that is common to the impact of the compass biped (§4.2). For the same sign analysis in the semicircular-foot model, see §4.3 of [`03_passive_semicircular.md`](03_passive_semicircular.md).

---

## 5. Numerical Solution Method

The stance phase numerically integrates the expression for $`\ddot{q}`$ derived in §3.6 using Dormand-Prince RK45 (adaptive step). Impact detection is performed by the zero-crossing test of §4.1, and when an impact is detected, the state is updated by the maps of §4.2–4.3 before integration continues.

---

## 6. Correspondence with the Code

This is the correspondence between the file organization of `2_PassiveWalking_Non_Semicircular/` in this repository and the theory.

| Theoretical item | Implementation file | Function / group of functions |
|---|---|---|
| Physical parameters (m, m_H, a, b, L, φ, g) | `parameter.hpp` | `namespace` constants |
| State vector $`[x, z, \theta_1, \theta_2, \dot{x}, \dot{z}, \dot{\theta}_1, \dot{\theta}_2]`$ | `parameter.hpp` | `State` type |
| Inertia matrix $`M(q)`$ — 4×4 | `get_M.hpp` | `makeM(...)` |
| Nonlinear term $`h(q, \dot{q})`$ | `get_h.hpp` | `makeH(...)` |
| Jacobian N of the velocity constraint | `get_N.hpp` | `makeN(...)` |
| Right-hand side of the stance-phase ODE | `dynamics.hpp` | `dynamics(double t, const State& q)` |
| Impact detection | `dynamics.hpp` | `detectCollision(...)` |
| Impact equations / leg swapping | `change.hpp` | `change(State& q)` |
| Main loop (integration + impact) | `main.cpp` | `main()` |

### 6.1 Principal Parameters (`parameter.hpp`)

A list including the parameter values used in Reference [2] is shown.

| Symbol | Name in code | Value (Reference [2]) | Unit | Meaning |
|---|---|---|---|---|
| m_H | Hip concentrated mass | 10.0 | kg | Concentrated mass of the hip |
| m | Leg mass (each leg) | 5.0 | kg | Mass of each leg |
| a | — | 0.5 | m | From foot tip to leg center of mass |
| b | — | 0.5 | m | From leg center of mass to hip (L = a + b = 1.0 m) |
| L | — | 1.0 | m | Leg length (= a + b) |
| φ | Slope inclination angle | 0.05 | rad | Inclination angle of the slope |
| g | Gravitational acceleration | 9.81 | m/s² | |

**Initial conditions** (representative values in Reference [2]):

$$
q(0) = \begin{bmatrix} 0  \cr  0  \cr  -0.175  \cr  0.275 \end{bmatrix}, \qquad \dot{q}(0) = \begin{bmatrix} 0  \cr  0  \cr  1.0  \cr  0.4 \end{bmatrix}
$$

### 6.2 Speeding Up the Numerical Integration

**Eigen** is used for the linear-algebra operations and **Dormand-Prince RK45 (adaptive step)** for the numerical integration. Because the stance phase is relatively smooth, the adaptive step allows fast simulation while maintaining accuracy with a small total number of steps.

---

## 7. Build and Run

```bash
cd 2_PassiveWalking_Non_Semicircular
cmake -S . -B build
cmake --build build
./build/passive_walker
```

Output files:
- `result.csv` — time and state vector
- `energy.csv` — time series of the mechanical energy
- `period.csv` — the period and step length of each step

Visualization:

```bash
python3 analyze.py
```

---

## 8. Changing Parameters

Edit the constants in `parameter.hpp` and rebuild.

**To change the slope inclination**: modify `phi`. If the slope is too gentle, walking may fail to occur (insufficient forward energy).

**To change the mass ratio**: changing the ratio of the hip mass m_H to the leg mass m changes the symmetry and period of the gait.

**To change the leg length**: changing a and b changes the center-of-mass position of the leg mass, which changes the natural frequency of the pendulum.

---

## 9. Example Results

With the default parameters, the system passes through an initial transient and converges to a limit-cycle gait with a constant period. Closed curves appear in the phase planes $`(\theta_1, \dot{\theta}_1)`$ and $`(\theta_2, \dot{\theta}_2)`$, and one can confirm in the oscillation of `energy.csv` how energy dissipates by a fixed amount at each impact and is replenished from the gravitational potential during the stance phase.

### 9.1 Walking Snapshot

![Walking snapshot of the point-foot compass biped](../figures/walking1.png)

This is a snapshot with the robot posture overlaid at constant time intervals. One can confirm how the support leg and swing leg swing like pendulums about the hip joint, how the support leg is swapped as the swing leg touches down, and how the robot advances horizontally with a constant step length. Because the leg posture repeats without collapsing significantly step by step, it can be qualitatively read that stable walking persists over a long period.

### 9.2 Correspondence with the Paper's Theoretical Predictions

Chapter 2 of Reference [2] shows that the point-foot compass biped model has a passive limit-cycle gait on a downward slope. This simulation result is consistent with that prediction:

- A constant step length and gait are repeated, and stable walking over a long period is established
- The swapping of the support leg and swing leg occurs regularly
- From the correspondence between the times and horizontal positions in the snapshot, the robot advances at a nearly constant walking speed

---

## 10. Contribution of This Implementation

`2_PassiveWalking_Non_Semicircular/` in this repository is a C++ implementation of the compass-biped passive walking model of Chapter 2 of Reference [2]. **The theory, model, and analysis results belong to Toshiaki Saka, the author of Reference [2].** In terms of implementation, the four-degree-of-freedom Lagrange equations and the ground-surface holonomic constraint at the support-leg contact point are rearranged, by explicitly eliminating the undetermined multipliers, into a form solved for the acceleration $`\ddot{q}`$, and together with the impact map (a velocity projection satisfying the fixing constraint of the new support leg) they constitute the cycle of one step. The purpose is thereby to develop this implementation base as OSS and, by providing a fast simulation using Eigen and Dormand-Prince RK45, to enable other researchers to advance their research on the foundation of this model.

For directions of research building on this code, see [`extending.md`](extending.md).

---

## 11. References

[2] **Toshiaki Saka** (2015): "Three-Degree-of-Freedom Passive Walking of a Compass Biped Considering Slipping Contact at the Support-Leg Contact Point," JAIST Master's Thesis, Chapter 2.
<https://hdl.handle.net/10119/12924>

All references cited in this repository are collected in [`references.md`](references.md).
