# Model 3 — Passive Walking with Slipping of a Semicircular-Foot Compass Biped

## About This Document

This document explains the theoretical background of the C++ implementation contained in this repository's `3_PassiveWalking_Semicircular/`, and how it corresponds to the code. The theory is based on Chapters 3–4 of Toshiaki Saka's master's thesis [2]. The contribution of this repository is limited to re-implementing that model in C++ and packaging it as a fast simulation using Eigen and the Dormand–Prince RK45 integrator.

For the theoretical foundations such as multibody dynamics, the Lagrange equations, and impact theory, we recommend reading [`fundamentals.md`](fundamentals.md) first.

---

## 1. Overview of the Model

This model adds two extensions to Model 2 (the point-foot compass biped).

1. **Addition of a semicircular foot**: The foot tip is not a point but a semicircular foot of radius R. Reference [2] shows that this substantially improves walking performance.
2. **Allowance of slipping contact**: The implicit assumption that "the stance-leg contact point does not slip relative to the slope" is removed, allowing the contact point to slip along the slope. The kinetic friction force is modeled with a Coulomb friction model.

![Semicircular-foot compass biped (with slipping)](../figures/model_saka_circular.png)

The greatest difference from the point-foot model (Model 2) is that the foot tip is replaced by a semicircle of radius R. During the stance phase, this semicircle advances by **rolling** over the slope. This geometry, in which the contact point moves along the circular arc as the leg swings, gives rise to terms containing the radius R in each Jacobian of the equations of motion. The concrete derivation of the contact-point coordinates and Jacobians, together with the corresponding geometric figures of the semicircular foot, is given in §3.3, §3.4, and §4.2.

The core contribution of Reference [2] is that it **numerically clarified the conditions under which passive walking with slipping contact stably occurs**, and in particular showed that **the grip effect produced by the kinetic friction force stabilizes the overall gait**. Whereas much prior research had regarded slipping as "a factor that hinders walking," it concludes that, under appropriate friction conditions, stable walking is possible even when slipping is allowed, and that the minimum constraint necessary for natural, stable walking is one degree of freedom (see [2] §3-4).

---

## 2. Original Paper

**[2] Toshiaki Saka** (2015): "Three-degree-of-freedom passive walking of a compass biped considering slipping contact of the stance-leg contact point," JAIST master's thesis, **Chapters 3–4**.
JAIST Repository: <https://hdl.handle.net/10119/12924>

The equations, figures, and notation in this document follow Chapters 3–4 of [2].

---

## 3. Generalized Coordinates and Equations of Motion

### 3.1 Generalized Coordinates

As in Model 2, we use the four-dimensional generalized coordinates

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 \end{bmatrix}^{\top}
$$

(see [2] §3.1.1). However, because slipping is now allowed, x and z are no longer "constrained constants" but state variables that change over time. The constraint of slipping along the downhill slope has one degree of freedom, so the motion has **3 degrees of freedom** (expanded from the 2 degrees of freedom of the point-foot model). This is the meaning of "three-degree-of-freedom passive walking" in the title of Reference [2].

### 3.2 Equations of Motion ([2] §3.1.1)

From the Lagrange equations, writing out the inertia term, centrifugal/Coriolis term, gravity term, control input, friction force, and floor reaction force (constraint force) explicitly, the stance-phase equations of motion can be written as

$$
\underbrace{M(q)\thinspace \ddot{q}}_{\text{inertia term}} + \underbrace{C(q,\dot{q})\thinspace \dot{q}}_{\text{centrifugal/Coriolis term}} + \underbrace{g(q)}_{\text{gravity term}} = \underbrace{S\thinspace u}_{\text{control input}} + \underbrace{J(q)^{\top}\lambda}_{\text{floor reaction force}} + \underbrace{J_{\mu}(\dot{q})^{\top}\lambda}_{\text{friction force}}
$$

(see [2] §3.1.1). Here we collect the nonlinear terms as $`h(q,\dot{q}) = C(q,\dot{q})\thinspace \dot{q} + g(q)`$. Because passive walking **uses no actuation force**, setting $`u = 0`$ eliminates the control-input term on the right-hand side, giving

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = J(q)^{\top}\lambda + J_{\mu}(\dot{q})^{\top}\lambda \qquad (3.1)
$$

The difference from the point-foot model (2.1) is that the **slipping-friction force term $`J_\mu(\dot{q})^\top\lambda`$ is added** to the right-hand side. Combining the Jacobians of the floor reaction force and the friction force into one by defining $`\hat{J}^{\top} = J^{\top} + J_{\mu}^{\top}`$, the equations of motion can be written compactly as

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = \hat{J}^{\top}\lambda
$$

(see [2] §3.1.1). In what follows, we derive the floor-reaction-force Jacobian $`J`$ (§3.3) and the friction-force Jacobian $`J_\mu`$ (§3.4) concretely from the contact geometry of the semicircular foot.

The inertia matrix $`M(q)`$ is a $`4\times4`$ symmetric matrix; for its concrete components, refer to [2] §3.1.1. Because the addition of the semicircular foot changes the contact-point geometry, it differs from the inertia matrix of the point-foot model.

### 3.3 Velocity Constraint and the Floor-Reaction-Force Jacobian ([2] §3.1.1)

**Contact-point coordinates of the semicircular foot**: Unlike the point-foot model, for the semicircular foot the contact point moves along the circular arc of the semicircle depending on the leg angle $`\theta_1`$. The figure below (Slides 16 and 17 of the final report of Reference [2]) enlarges the contact region of the semicircular foot on the stance (support) side, with the parameters $`\theta_1,\ \phi,\ (x, z),\ (x', z')`$ written in without omission.

![Contact geometry of the stance-side semicircular foot (red = support leg, dashed circle = foot of radius R, green = contacting arc, θ₁ = support-leg angle, φ = slope inclination, (x,z) = contact point, (x',z') = intersection of leg axis and arc)](../figures/saka_semicircular_foot.png)

The correspondence between the parameters and symbols in the figure is as follows.

- **Red line**: the support leg (link). Its inclination from the reference line (thin blue line) is the support-leg angle $`\theta_1`$.
- **Dashed circle**: the semicircular foot of radius $`R`$ (the rounded foot at the leg tip).
- **Green arc**: the edge of the semicircular foot that actually makes rolling contact with the floor (the black slope).
- **$`\phi`$**: the inclination angle of the slope (the angle between the orange vertical line and the reference line in the figure).
- **$`(x, z)`$**: the stance-leg contact point as a generalized coordinate (the lower yellow dot in the figure, the point where the foot touches the slope).
- **$`(x', z')`$**: the point where the leg axis intersects the arc of the semicircular foot (the upper-left yellow dot in the figure). The $`(\bar{x}, \bar{z})`$ in the equation below corresponds to this $`(x', z')`$.

When the leg swings back and forth ($`\theta_1`$ changes), the contact point moves along this arc. Considering a semicircular foot of radius $`R`$, the point $`(\bar{x}, \bar{z}) \equiv (x', z')`$ on the arc is geometrically determined from the contact point $`(x, z)`$ as

$$
\begin{bmatrix} \bar{x}  \cr  \bar{z} \end{bmatrix} = \begin{bmatrix} x + R\sin\theta_1 - R\sin\phi  \cr  z + R\cos\theta_1 - R\cos\phi \end{bmatrix}
$$

(see [2] §3.1.1). **Correspondence between the terms of the equation and the figure**: the first term $`(x, z)`$ on the right-hand side is the reference contact point (the lower yellow dot in the figure); the terms $`R\sin\theta_1,\thinspace R\cos\theta_1`$ represent the displacement over radius $`R`$ along the leg direction (angle $`\theta_1`$) (the direction of the red line in the figure); and the terms $`-R\sin\phi,\thinspace -R\cos\phi`$ represent the offset over radius $`R`$ along the slope-normal direction (inclination $`\phi`$). The sum of these two determines the contact point $`(x', z')`$ on the arc. For $`R = 0`$ (point foot) all of these $`R`$ terms vanish, and $`(\bar{x}, \bar{z})`$ coincides with $`(x, z)`$.

Differentiating this with respect to time, the velocity of the contact point is

$$
\frac{d}{dt}\begin{bmatrix} \bar{x}  \cr  \bar{z} \end{bmatrix} = \begin{bmatrix} \dot{x} + R\dot{\theta}_1\cos\theta_1  \cr  \dot{z} - R\dot{\theta}_1\sin\theta_1 \end{bmatrix}
$$

**Velocity constraint**: If the stance-leg contact point is allowed to slip along the slope, the velocity constraint against slipping in the slope direction becomes, using the contact-point velocity, the single equation

$$
\dot{\bar{x}}\thinspace \tan\phi + \dot{\bar{z}} = 0 \qquad (3.2)
$$

(see [2] §3.1.1). Substituting the contact-point velocity above gives

$$
-(\dot{x} + R\dot{\theta}_1\cos\theta_1)\tan\phi = \dot{z} - R\dot{\theta}_1\sin\theta_1
$$

and rewriting this in terms of the generalized coordinates in the form $`J\dot{q} = 0`$, the **floor-reaction-force Jacobian** is

$$
J = \begin{bmatrix} \tan\phi & 1 & R(\cos\theta_1\tan\phi - \sin\theta_1) & 0 \end{bmatrix}
$$

(see [2] §3.1.1). For the point-foot model ($`R = 0`$), the third component vanishes and this coincides with $`J = [\tan\phi \thickspace \thickspace  1 \thickspace \thickspace  0 \thickspace \thickspace  0]`$; the essential difference is that for the **semicircular foot a third component that depends on the radius $`R`$ and the support-leg angle $`\theta_1`$ appears**. Whereas the point-foot model had two constraints on $`(x, z)`$, the slipping version has only one, so the number of motion degrees of freedom increases by one.

### 3.4 Kinetic Friction Force ([2] §3.1.1)

Coulomb kinetic friction acts between the stance-leg contact point and the slope. The direction of the friction force is opposite to the direction of the slip velocity of the contact point, and its magnitude is proportional to the normal force. For the slip velocity, we use the **tangential velocity of the contact point** $`\dot{\bar{x}} = \dot{x} + R\dot{\theta}_1\cos\theta_1`$ obtained in §3.3 (for the point foot, $`R = 0`$, so it coincides with $`\dot{x}`$). Letting the friction coefficient be $`\mu_0`$, the (signed) friction-force coefficient is formulated as

$$
\mu = -\mu_{0} \tanh\negthinspace \left(\dfrac{c\thinspace (\dot{x} + R\dot{\theta}_1\cos\theta_1)}{\cos\phi}\right) \qquad (3.3)
$$

(see [2] §3.1.1). The tanh is used to prevent the numerical oscillation (chattering) that occurs when the sign of the friction force reverses near zero slip velocity. The value c = 100 is the one used in Reference [2]. This $`\mu`$ corresponds to `m_val` in the implementation (`get_N.hpp`) and to the friction velocity `v_tan = dx + R*dth1*cos(th1)`.

**Friction-force Jacobian**: The friction force acts at the **contact point (the point of tangency between the red line and the green arc) in the direction along the slope** (the tangential direction) in the figure of §3.3. Slide 17 of the final report of Reference [2] shows how the friction coefficient $`\mu`$ is obtained from geometric conditions on top of this contact geometry (the same figure as in §3.3). Projecting the friction force onto the generalized coordinates from the same semicircular-foot contact geometry, the friction-force Jacobian is

$$
J_{\mu} = \begin{bmatrix} \mu & -\mu\tan\phi & \mu R(\cos\theta_1 + \sin\theta_1\tan\phi) & 0 \end{bmatrix}
$$

(see [2] §3.1.1). **Correspondence between the equation and the figure**: whereas $`J`$ (floor reaction force, §3.3) corresponds to the constraint in the slope-**normal** direction, $`J_\mu`$ corresponds to the force in the slope-**tangential** direction at the contact point. The reason the radius $`R`$ and support-leg angle $`\theta_1`$ again appear in the third component is that the contact point moves along the arc (the green arc in the figure); for $`R = 0`$ it degenerates to $`J_\mu = [\mu,\thinspace -\mu\tan\phi,\thinspace 0,\thinspace 0]`$. This concretely determines the combined Jacobian $`\hat{J}^{\top} = J^{\top} + J_{\mu}^{\top}`$ defined in §3.2.

**Confirmation of energy dissipation**: Substituting this friction model into the equations of motion, the time rate of change of the mechanical energy is

$$
\dot{E} = -\dfrac{\mu_{0}\thinspace \dot{x}}{\cos^{2}\negthinspace \phi}\tanh\negthinspace \left(\dfrac{c\thinspace \dot{x}}{\cos\phi}\right) \leq 0
$$

which is proved to be always non-increasing (dissipative) (see [2] §3.1.1).

### 3.5 Elimination of the Constraint Force

We combine the equations of motion (3.1), the time derivative of the velocity constraint (3.2), and the kinetic friction force (3.3), eliminate the undetermined multiplier $`\lambda`$, and rearrange into a numerically integrable form solved for $`\ddot{q}`$.

From the combined form $`M\ddot{q} + h = \hat{J}^{\top}\lambda`$ of §3.2, we obtain $`\ddot{q} = M^{-1}(\hat{J}^{\top}\lambda - h)`$. Substituting this into the time derivative of the velocity constraint $`J\ddot{q} = 0`$ gives

$$
J\ddot{q} = J\thinspace M^{-1}(q)\big(\hat{J}^{\top}\lambda - h(q,\dot{q})\big) = 0
$$

and solving for $`\lambda`$ yields

$$
\lambda = \big(J\thinspace M^{-1}(q)\thinspace \hat{J}^{\top}\big)^{-1} J\thinspace M^{-1}(q)\thinspace h(q,\dot{q})
$$

Substituting this back gives the numerically integrable form

$$
\ddot{q} = M^{-1}(q)\big(\hat{J}^{\top}\lambda - h(q,\dot{q})\big)
$$

(see [2] §3.1.1).

Note that here we have simplified the time derivative of the velocity constraint to $`J\ddot{q} = 0`$, but because $`J`$ depends on $`\theta_1`$, strictly speaking $`\frac{d}{dt}(J\dot{q}) = J\ddot{q} + \dot{J}\dot{q} = 0`$. The implementation (`get_N.hpp`) includes this $`\dot{J}\dot{q}`$ term as `Jq = [0, 0, -R\dot{\theta}_1(\sin\theta_1\tan\phi + \cos\theta_1), 0]` and computes it in the form $`\lambda = (J M^{-1}\hat{J}^{\top})^{-1}(J M^{-1} h - \dot{J}\dot{q})`$. For the detailed algorithm, refer to the end of [2] §3.1.1.

---

## 4. Impact Equations — How to Connect One Step to the Next

### 4.1 Collision Detection ([2] §3.1.2)

The instant at which the swing-leg tip contacts the slope is detected by a zero-crossing test based on the geometric condition of the semicircular foot. The geometric relationship is more complex than in the point-foot case, but the principle is the same.

Specifically, we detect the instant when the contact condition

$$
f(\theta_{1},\theta_{2}) = \theta_{1} + \theta_{2} - 2\phi
$$

crosses zero (from the negative side to the positive side) (see [2] §3.1.2).

### 4.2 Impact Equations

The impact is treated as an inelastic collision, and from conservation of momentum the velocity map

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_{I}(q)^{\top}\lambda_{I} \qquad (3.4)
$$

is obtained. The constraint Jacobian at impact, $`J_I`$, takes a complex form when slipping contact is allowed. Specifically, it accounts for both the condition on the velocity of the new support-leg (former swing-leg) tip and the slipping constraint (see [2] §3.2).

**Contact-point coordinates of the swing-leg tip**: The figure below (Slide 18 of the final report of Reference [2]) enlarges the geometry at the instant when the colliding **swing-leg** side semicircular foot touches down on the slope.

![Contact geometry of the swing-side semicircular foot (blue = swing leg, dashed circle = foot of radius R, green = contacting arc)](../figures/saka_semicircular_foot_swing.png)

The figure is read in the same way as §3.3 (stance side), with the difference that it is the swing leg (**blue line**, angle $`\theta_2`$) that touches down. The contact-point coordinates $`(\bar{x}, \bar{z})`$ of the colliding swing-leg-side semicircular-foot tip are determined, using the leg length $`L = a + b`$ and radius $`R`$, as

$$
\begin{bmatrix} \bar{x}  \cr  \bar{z} \end{bmatrix} = \begin{bmatrix} x + L\sin\theta_1 - (L-R)\sin\theta_2 - R\sin\phi  \cr  z + L\cos\theta_1 - (L-R)\cos\theta_2 - R\cos\phi \end{bmatrix}
$$

(see [2] §3.2). **Correspondence between the equation and the figure**: from the reference stance-leg contact point $`(x, z)`$, first the **hip position reached by going up** the support leg by the leg length $`L`$, $`L\sin\theta_1,\thinspace L\cos\theta_1`$; next the terms $`-(L-R)\sin\theta_2,\thinspace -(L-R)\cos\theta_2`$ (the direction of the blue line) that go down the swing leg to the foot center by $`L - R`$; and finally the slope-normal offset $`-R\sin\phi,\thinspace -R\cos\phi`$ heading from the foot center toward the contact point on the slope (the point of tangency of the green arc); the sum of these determines the swing-leg-tip contact point. Here $`\theta_2`$ is the swing-leg angle; whereas the stance-side contact-point coordinates (§3.3) depended only on $`\theta_1`$, the swing-leg tip depends on both $`\theta_1`$ and $`\theta_2`$. Differentiating with respect to time gives

$$
\frac{d}{dt}\begin{bmatrix} \bar{x}  \cr  \bar{z} \end{bmatrix} = \begin{bmatrix} \dot{x} + L\dot{\theta}_1\cos\theta_1 - (L-R)\dot{\theta}_2\cos\theta_2  \cr  \dot{z} - L\dot{\theta}_1\sin\theta_1 + (L-R)\dot{\theta}_2\sin\theta_2 \end{bmatrix}
$$

Substituting this into the velocity constraint $`\dot{\bar{x}}\tan\phi + \dot{\bar{z}} = 0`$ and rearranging into the form $`J_I\dot{q} = 0`$, the **Jacobian at impact** is

$$
J_I = \begin{bmatrix} \tan\phi & 1 & L\cos\theta_1\tan\phi - L\sin\theta_1 & \cos\theta_2\tan\phi + (L-R)\sin\theta_2 \end{bmatrix}
$$

(see [2] §3.2). Whereas the stance-phase $`J`$ (§3.3) had no fourth component (the contribution of the swing-leg angle $`\theta_2`$), at impact the swing-leg tip touches down, so a characteristic feature is that a fourth component depending on $`\theta_2`$ appears.

### 4.3 Sign Analysis of the Impact Impulse $`\lambda_I`$ ([2] §3.2)

In [2] §3.2, a detailed analysis of the sign of the impulse (undetermined multiplier $`\lambda_I`$) that arises at impact is performed. Decomposing the impulse vector into components,

$$
\lambda_I = \begin{bmatrix} \lambda_{I1}  \cr  \lambda_{I2} \end{bmatrix}
$$

- $`\lambda_{I2}`$ is the component representing the normal-direction impulse that the new support leg receives from the floor at impact.
- Reference [2] rigorously proves that **$`\lambda_{I2} > 0`$ always holds** (see [2] §3.2.3).

This means that "at impact a force acts in the direction in which the floor pushes the leg back," which is a physically natural result. This sign determination provides the basis for deciding whether, after the impact, the system transitions to a double-support phase or immediately to single support. Reference [2] shows that **walking is established when, at impact, the trailing leg instantly leaves the floor and the leading leg (the new support leg) enters the stance phase**, and that this condition is expressed by $`\lambda_{I1} < 0`$ and $`\lambda_{I2} > 0`$. Here $`\lambda_{I1}`$ is the impulse of the trailing leg and $`\lambda_{I2}`$ is that of the leading leg. If this is not satisfied, double support continues and walking is not established (see [2] §3.2). For a figure of the leading-leg and trailing-leg impulses at impact and the branching into double support / single support, refer to §4.4 of the point-foot model [`02_passive_pointfoot.md`](02_passive_pointfoot.md).

Because the robot parameters ($`\theta_1, \theta_2, l, a, m_H, m`$) are all non-negative, setting the auxiliary variables that govern the impulse as $`\alpha, \beta, \gamma`$ (corresponding to $`N_1, N_2, D`$, respectively) and analyzing the signs, in the region where $`\alpha, \beta, \gamma > 0`$, $`\lambda_{I1} < 0`$ and $`\lambda_{I2} > 0`$ always hold in the walkable cases.

The figure below **reproduces this sign relationship in this repository**. The impact impulse $`\lambda_I = -(\hat{J}_I M^{-1} \hat{J}_I^{\top})^{-1} \hat{J}_I \dot{q}^-`$ is evaluated at a representative impact posture against $`\beta, \gamma`$ (with the horizontal axis $`\gamma`$ on a logarithmic scale), using the implementation's inertia matrix $`M(q)`$ (`get_M`) and the semicircular-foot contact Jacobian (which uses $`(L-R)`$ in the $`\theta_2`$ term because the heel touchdown of the leading leg lies on the arc). Because the raw impulse [Ns] diverges in proportion to the hip mass $`\gamma`$, the values normalized by the total mass $`(2m+m_H)`$ [m/s] are shown. The leading-leg impulse $`\lambda_{I2}`$ is positive over the entire domain, and the trailing-leg impulse $`\lambda_{I1}`$ is negative over almost the entire domain, consistent with the sign conditions of the paper ($`\lambda_{I1}`$ becomes slightly positive only in the corner where the hip mass is extremely small, but this is an approximate deviation caused by evaluating all $`(\beta,\gamma)`$ at a single representative impact state; in the actual gait for each parameter, $`\lambda_{I1}<0`$ is preserved at its own intrinsic impact posture). The figures are generated by `3_PassiveWalking_Semicircular/impulse_sweep.cpp` and `impulse_analysis.py`.

| Trailing-leg impulse $`\lambda_{I1} < 0`$ (negative over almost the entire domain) | Leading-leg impulse $`\lambda_{I2} > 0`$ (positive over the entire domain) |
|---|---|
| ![Reproduction plot of trailing-leg impulse λ_I1 (semicircular foot, total-mass normalized)](../figures/impulse_lambda1_sc.png) | ![Reproduction plot of leading-leg impulse λ_I2 (semicircular foot, total-mass normalized)](../figures/impulse_lambda2_sc.png) |

---

## 5. Numerical Method

The stance phase numerically integrates the equation for $`\ddot{q}`$ derived in §3.5 using the Dormand–Prince RK45 (adaptive-step) integrator. Collision detection is performed by the zero-crossing test of §4.1, and when a collision is detected the velocity is updated by the map of §4.2.

Because using tanh for the friction force keeps the right-hand-side function smooth, the integration is stable even with an adaptive-step method.

---

## 6. Correspondence with the Code

The file structure of this repository's `3_PassiveWalking_Semicircular/` and its correspondence with the theory.

| Theoretical item | Implementation file | Function(s) |
|---|---|---|
| Physical parameters (m, m_H, a, b, L, R, φ, μ₀, c, g) | `parameter.hpp` | `namespace` constants |
| State vector [x, z, θ₁, θ₂, ẋ, ż, θ̇₁, θ̇₂] | `parameter.hpp` | `State` type |
| Inertia matrix M(q) — 4×4 (semicircular-foot compatible) | `get_M.hpp` | `makeM(...)` |
| Nonlinear term h(q, q̇) | `get_h.hpp` | `makeH(...)` |
| Constraint Jacobian N + friction term | `get_N.hpp` | `makeN(...)` |
| Stance-phase ODE right-hand side | `dynamics.hpp` | `dynamics(double t, const State& q)` |
| Collision detection (zero-crossing) | `dynamics.hpp` | `detectCollision(...)` |
| Impact equations / leg swap | `change.hpp` | `change(State& q)` |
| Main loop | `main.cpp` | `main()` |

### 6.1 Main Parameters (`parameter.hpp`)

| Symbol | Meaning |
|---|---|
| m | Mass of each leg |
| m_H | Concentrated mass of the hip |
| a, b | Distances foot tip → leg mass → hip (L = a + b) |
| R | Radius of the semicircular foot |
| φ | Inclination angle of the slope |
| μ₀ | Maximum value of the Coulomb kinetic friction coefficient |
| c | Sharpness of the tanh smoothing |
| g | Gravitational acceleration |

### 6.2 Output Files

In addition to `result.csv` (state time series), this model also outputs the following analysis files.

- `energy.csv` — time series of the mechanical energy
- `lambda.csv` — time series of the undetermined multipliers at impact (impulse of the constraint force)
- `lambda_theory.csv` — the theoretical values computed analytically (corresponding to the proof in [2] §3.2)
- `period.csv` — the period and step length of each step

By comparing `lambda.csv` and `lambda_theory.csv`, one can confirm that the numerical computation agrees with the theoretical prediction of Reference [2].

### 6.3 Acceleration of the Numerical Integration

We use **Eigen** for the linear-algebra operations and the **Dormand–Prince RK45 (adaptive step)** for the numerical integration. Thanks to the tanh smoothing of the friction force, large steps can be taken except in the region of abrupt change just before impact.

---

## 7. Build and Run

```bash
cd 3_PassiveWalking_Semicircular
cmake -S . -B build
cmake --build build
./build/sc_walker
```

Because the output files are large, be mindful of disk space on the first run. `data.zip` is a compressed archive of past reference results.

Visualization:

```bash
python3 analyze.py
```

---

## 8. Bifurcation Phenomena and the Range of Stable Walking ([2] §3-4)

One of the important results of Reference [2] is the **bifurcation phenomenon** that appears when the friction coefficient $`\mu_0`$ is varied (analysis results at slope inclination $`\phi = 0.05`$ rad).

| Range of $`\mu_0`$ | Type of gait |
|---|---|
| $`0.532 < \mu_0`$ | Walking not established (excessive friction) |
| $`0.390 \leq \mu_0 \leq 0.532`$ | **Stable period-1 limit-cycle walking** |
| $`\mu_0 < 0.390`$ | Period-2 → period-4 → chaos (bifurcation phenomenon) |

The smaller $`\mu_0`$ is, the more easily the contact point slips; below 0.390 the gait undergoes period-doubling bifurcation, and as it decreases further a period-4 limit cycle is observed (see [2] §3).

Also, when $`\mu_0`$ exceeds 0.532, the model's assumption (the presence of slipping contact) no longer holds (it approaches perfectly fixed contact), and the walking exhibits different behavior.

The figure below is the bifurcation diagram of the per-step period against the friction coefficient $`\mu_0`$. One can read that period-1 undergoes period-doubling bifurcation into period-2 around $`\mu_0 \approx 0.39`$, and below that it reaches multi-period, chaotic behavior (the enlarged view shows the bifurcation structure over 0.39–0.41).

![Bifurcation diagram of the walking period against the friction coefficient μ₀](../figures/saka_result_period_mu0.png)

Note that this range in which stable walking is established ($`0.390 \leq \mu_0 \leq 0.532`$) overlaps with the range of kinetic friction coefficients taken by real road-surface materials, which can be said to be a physically reasonable result.

| Road surface | Guideline kinetic friction coefficient $`\mu_0`$ |
|---|---|
| Dry asphalt | around 0.8 |
| Wet asphalt | 0.6 – 0.4 |
| Snowy road | 0.5 – 0.35 |
| Compacted-snow road | 0.35 – 0.2 |
| Icy road | 0.2 – 0.1 or below |

(Source: compilation from the final-report slides of [2])

### 8.1 Example of a Period-4 Gait ([2] §3)

Taking $`\mu_0`$ in the bifurcation region (around 0.39), a period-4 limit-cycle gait appears. Here the per-step period and impact impulse repeat the same pattern with four steps forming one cycle. The left figure below is the per-step period, and the right figure is the impulses of the leading and trailing legs at each step. It can be confirmed that even in the period-4 gait, walking continues as long as the impulse conditions $`\lambda_{I1} < 0`$ (blue) and $`\lambda_{I2} > 0`$ (orange) are preserved at each step.

| Walking period of the period-4 gait | Impact impulse of the period-4 gait (blue $`\lambda_{I1}<0`$ / orange $`\lambda_{I2}>0`$) |
|---|---|
| ![Walking period of the period-4 gait](../figures/saka_result_period4_step.png) | ![Impact impulse of the period-4 gait](../figures/saka_result_period4_impulse.png) |

## 9. Changing Parameters

**Changing the friction coefficient $`\mu_0`$**: Reference [2] clarifies the range of $`\mu_0`$ in which stable walking is established through numerical analysis (see the table in §8). Making $`\mu_0`$ smaller increases slipping, and if it is too small, bifurcation occurs.

**Changing the radius R of the semicircular foot**: Reference [2] shows that walking performance improves as R is increased from 0 (point foot) to a finite value. Making it extremely large breaks the geometry, so adjust within a realistic range.

**Slope inclination φ**: Making it steeper increases the walking speed, but also increases the energy dissipation at impact.

---

## 10. Example Results

With the default parameters, after an initial transient the system converges to constant-period three-degree-of-freedom passive walking. Looking at the energy time series, one can see that during the stance phase the dissipation due to kinetic friction and the replenishment from gravitational potential balance, and that step-like dissipation occurs at impact.

### 10.1 Walking Snapshot

![Walking snapshot of the semicircular-foot compass biped](../figures/walking2.png)

A snapshot in which the robot posture is overlaid at constant time intervals. One can confirm from the figure that the foot tip has a semicircular shape of radius R rather than a point, and read how the support leg advances while rolling around the contact point. Compared with the point-foot model (Model 2), it is visually apparent that the transition from touchdown to lift-off is made smoother by the rolling of the semicircular foot.

### 10.2 Correspondence with the Theoretical Prediction of the Paper

Chapters 3–4 of Reference [2] show that stable passive walking is established even under the addition of the semicircular foot and the allowance of slipping contact. These simulation results are consistent with this prediction:

- A constant step length and gait are repeated, and stable limit-cycle walking is established.
- The geometry of the semicircular foot (rolling contact) can be confirmed in the snapshot.
- The energy time series shows the periodic structure of dissipation/replenishment during the stance phase and step-like dissipation at impact.

### 10.3 Bifurcation against the Semicircular-Foot Radius R

As the radius $`R`$ of the semicircular foot is increased from 0 (point foot), the walking speed and gait change continuously. The figure below is a bifurcation diagram of the walking speed with $`R`$ on the horizontal axis, for three parameter settings (Case 1–3). In the region where $`R`$ is small, period-1 stable walking is established; as $`R`$ is increased, the walking speed decreases while undergoing period-doubling bifurcation, eventually reaching chaotic behavior. The value of $`R`$ at which the bifurcation begins depends on the friction coefficient $`\mu_0`$ and the slope inclination $`\phi`$, and differs for each Case.

| Bifurcation diagram of walking speed against radius R | Parameters of each Case |
|---|---|
| ![Bifurcation diagram of walking speed against radius R](../figures/saka_result_bifurcation_R.png) | ![Parameters of Cases 1–3](../figures/saka_result_bifurcation_R_cases.png) |

This result quantitatively supports the parameter sensitivity described in "Changing the radius R of the semicircular foot" in §9. $`R`$ is not simply a parameter that improves walking performance in one direction; when it moves outside the appropriate range, it acts as a bifurcation parameter that induces period-doubling bifurcation and chaos.

### 10.4 A Report on the Effect of the Semicircular Foot (Supplement)

Regarding the effect of the addition of the semicircular foot on walking performance, different aspects are reported within Reference [2]. As described in §1 of this document, Reference [2] shows that the addition of the semicircular foot can improve walking performance. On the other hand, the final report (presentation materials) of Reference [2] also reports a more limited, cautious evaluation.

- The motivation for introducing the semicircular foot was based on the hypothesis that the **reaction force** arising at the instant when the point foot (needle-like foot tip) touches down might be canceled by the **rolling** of the semicircular foot (see [2] final report).
- However, when walking with the semicircular foot was verified under the **same conditions** as the non-slipping slope (slope inclination $`\phi = 0.05`$, friction coefficient $`\mu_0 = 0.4`$), it was reported that **walking was not established with the semicircular foot** (whereas it is established without the semicircular foot). At this time the walking period changed from "infinite period (walking not established)" to "finite period."
- This verification suggests that one cannot generally say "adding a semicircular foot necessarily improves walking performance," and that the gait characteristics with and without the semicircular foot are **qualitatively different**. A full-fledged analysis of the stability and walking performance of the semicircular foot was positioned as future work as of the final report of Reference [2].

Therefore, when interpreting the results of this implementation, it is appropriate to regard the effect of the semicircular foot not as a "uniform performance improvement" but, as shown in §10.3, as a **bifurcation phenomenon that strongly depends on the parameters (R, $`\mu_0`$, $`\phi`$)**.

For reference, the default robot parameters used in the above verification are shown.

![Default robot parameters (m_H, m, a, b, L, φ, μ₀, c)](../figures/saka_parameters.png)

---

## 11. Contribution of This Implementation

This repository's `3_PassiveWalking_Semicircular/` is a C++ implementation of the three-degree-of-freedom passive walking model of Chapters 3–4 of Reference [2]. **The theory, model, and analysis results belong to Toshiaki Saka, the author of Reference [2].** In the implementation, the Coulomb kinetic friction force is smoothed with tanh to preserve the continuity of the right-hand-side function, and an impact map based on the slipping contact (a single velocity constraint) and the contact geometry of the semicircular foot is incorporated. The aim is thereby to develop this implementation base as OSS and, by providing a fast simulation using Eigen and the Dormand–Prince RK45, to enable other researchers to advance research on the basis of this model.

In particular, **the analysis of walking with slipping contact** is an area with few research examples, and we hope that this implementation will serve as a starting point for new research.

---

## 12. References

[2] **Toshiaki Saka** (2015): "Three-degree-of-freedom passive walking of a compass biped considering slipping contact of the stance-leg contact point," JAIST master's thesis, Chapters 3–4.
<https://hdl.handle.net/10119/12924>

All references cited in this repository are compiled in [`references.md`](references.md).
