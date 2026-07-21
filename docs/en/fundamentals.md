# Fundamentals — Robot Control and Multi-Body Dynamics

This document explains the theoretical foundations of the bipedal walking robots covered in this repository.  
The material is compiled from the lecture notes "On the Equations of Motion" (2020-01-02) and "Research Report for the Graduate Master's Program" produced in the Fumihiko Asano Laboratory (JAIST).

---

## 1. What Is Multi-Body Dynamics?

**Multi-Body Dynamics (MBD)** is the discipline that, for a mechanical system composed of multiple rigid bodies, takes as input the mass properties of each rigid body, the joint constraints, the prescribed motions, and the loads, and computes the system's time response (positions, velocities, accelerations, and joint reaction forces).

Taking a double rigid-body pendulum as an example — a system in which a ceiling and two rigid bodies are connected by two hinges — MBD lets us analyze:

- how the positions and velocities of the pendulum change over time
- what forces act at the two hinges.

### General Procedure for MBD Analysis

1. Define the properties of each rigid body (mass $`m`$, center-of-mass position, inertia tensor).
2. Define the interaction conditions between rigid bodies (forces and constraints).
3. Mechanically generate the equations of motion based on formulations such as the Lagrange equations.
4. Integrate them numerically using an ODE solver (e.g., MATLAB's `ode45`).

All of the bipedal walking robots covered in this repository are described within this framework.

---

## 2. Generalized Coordinates

The set of independent variables chosen to describe the state of a system is called the **generalized coordinates**. For a compass-like biped, a typical choice is

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 \end{bmatrix}^\top
$$

Here $`(x, z)`$ is the position of the support-leg tip, $`\theta_1`$ is the absolute angle of the support leg, and $`\theta_2`$ is the absolute angle of the swing leg.

Principles for choosing generalized coordinates:

- **Independence**: contain no redundant variables.
- **Completeness**: be able to describe all degrees of freedom of the system.
- **Convenience**: allow the constraints to be expressed simply.

By expressing the Cartesian position of each mass (its center-of-mass coordinates) in terms of the generalized coordinates, the kinetic energy $`T`$ and the potential energy $`U`$ can be written out as functions of $`q`$ and $`\dot{q}`$.

---

## 3. Newton's Equation of Motion

As a fundamental law of physics, when a force $`F`$ acts on a body of mass $`m`$,

$$
F = ma = m\ddot{x}
$$

holds (Newton's second law). Here $`\ddot{x}`$ is the acceleration (the second time derivative of position).

### Relationship Between Position, Velocity, and Acceleration

$$
\text{position} \ x(t) \xrightarrow{\text{differentiate}} \text{velocity} \ \dot{x}(t) = \frac{dx}{dt} \xrightarrow{\text{differentiate}} \text{acceleration} \ \ddot{x}(t) = \frac{d^2x}{dt^2}
$$

Integrating acceleration over time yields velocity, and integrating velocity over time yields position.

Newton's equation can be used directly for the translational motion of a biped, but to **systematically handle rotational motion, gravitational components, and joint constraints**, the Lagrange equations of the next section are powerful.

---

## 4. The Lagrange Equations

### 4.1 Definition

Using the Lagrangian $`L = T - U`$ (kinetic energy − potential energy), the Lagrange equation with respect to a generalized coordinate $`q_i`$ can be written as

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_i} - \frac{\partial L}{\partial q_i} = \tau_i
$$

where $`\tau_i`$ is the generalized force conjugate to the generalized coordinate $`q_i`$ (the component of joint torques or external forces).

### 4.2 Equivalence with Newton's Equations

The Lagrange equations are mathematically equivalent to Newton's equations of motion. Their advantages are:

- **No need to compute second derivatives directly** (only partial derivatives of energy are required).
- Rotation and translation can be handled in a unified manner.
- Constraints can be introduced systematically.

### 4.3 Application to the Double Pendulum — Full Derivation

We derive the equations of motion of a two-link system (double pendulum) following the flow: center-of-mass coordinates of each link → velocities → Lagrangian → substitution into the Lagrange equations. The target model is shown in the figure below.

![Parameters of the two-link (double pendulum) model (link lengths r and l, masses m, angles θ, gravity g)](../figures/lagrange_two_link.png)

#### 4.3.1 Model Setup

Consider a double pendulum in a vertical plane.

```
 O (fixed end)
 |
 | l₁, m₁
 |
 P₁ (joint)
 |
 | l₂, m₂
 |
 P₂ (tip)
```

**Parameters**:

| Symbol | Meaning |
|------|------|
| $`l_1,\ l_2`$ | Lengths of links 1 and 2 |
| $`m_1,\ m_2`$ | Point masses concentrated at the tips of links 1 and 2 |
| $`q_1,\ q_2`$ | Angle of each link from the downward vertical (clockwise positive) |
| $`g`$ | Gravitational acceleration |

**Generalized coordinates**: $`q = (q_1,\ q_2)^\top`$

---

#### 4.3.2 Step 1: Position of Each Point Mass

Take the fixed end O as the origin, the $`x`$ axis pointing horizontally to the right, and the $`y`$ axis pointing vertically upward.

**Position of the point mass $`m_1`$ (tip $`P_1`$ of link 1)**:

$$
x_1 = l_1 \sin q_1, \qquad y_1 = -l_1 \cos q_1
$$

**Position of the point mass $`m_2`$ (tip $`P_2`$ of link 2)**:

$$
x_2 = l_1 \sin q_1 + l_2 \sin q_2, \qquad y_2 = -l_1 \cos q_1 - l_2 \cos q_2
$$

---

#### 4.3.3 Step 2: Velocity of Each Point Mass

Differentiate the positions with respect to time.

**Velocity of the point mass $`m_1`$**:

$$
\dot{x}_1 = l_1 \dot{q}_1 \cos q_1, \qquad \dot{y}_1 = l_1 \dot{q}_1 \sin q_1
$$

Square of the speed:

$$
v_1^2 = \dot{x}_1^2 + \dot{y}_1^2 = l_1^2 \dot{q}_1^2
$$

**Velocity of the point mass $`m_2`$**:

$$
\dot{x}_2 = l_1 \dot{q}_1 \cos q_1 + l_2 \dot{q}_2 \cos q_2
$$

$$
\dot{y}_2 = l_1 \dot{q}_1 \sin q_1 + l_2 \dot{q}_2 \sin q_2
$$

Square of the speed (using the addition formula $`\cos A \cos B + \sin A \sin B = \cos(A - B)`$):

$$
v_2^2 = \dot{x}_2^2 + \dot{y}_2^2 = l_1^2 \dot{q}_1^2 + l_2^2 \dot{q}_2^2 + 2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)
$$

---

#### 4.3.4 Step 3: Kinetic Energy $`T`$

$$
T = \frac{1}{2} m_1 v_1^2 + \frac{1}{2} m_2 v_2^2
$$

Substituting each term and expanding:

$$
T = \frac{1}{2} m_1 l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 \Bigl(l_1^2 \dot{q}_1^2 + l_2^2 \dot{q}_2^2 + 2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)\Bigr)
$$

Rearranging:

$$
T = \frac{1}{2}(m_1 + m_2) l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 l_2^2 \dot{q}_2^2 + m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)
$$

---

#### 4.3.5 Step 4: Potential Energy $`U`$

Taking the fixed end O as the reference height:

$$
U = m_1 g y_1 + m_2 g y_2 = -m_1 g l_1 \cos q_1 - m_2 g (l_1 \cos q_1 + l_2 \cos q_2)
$$

$$
U = -(m_1 + m_2)\thinspace  g\thinspace  l_1 \cos q_1 - m_2\thinspace  g\thinspace  l_2 \cos q_2
$$

---

#### 4.3.6 Step 5: The Lagrangian

$$
L = T - U = \frac{1}{2}(m_1 + m_2) l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 l_2^2 \dot{q}_2^2 + m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2) + (m_1 + m_2) g l_1 \cos q_1 + m_2 g l_2 \cos q_2
$$

---

#### 4.3.7 Step 6: Applying the Lagrange Equations

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_i} - \frac{\partial L}{\partial q_i} = \tau_i \qquad (i = 1, 2)
$$

**Terms with respect to $`q_1`$**:

$$
\frac{\partial L}{\partial \dot{q}_1} = (m_1 + m_2) l_1^2 \dot{q}_1 + m_2 l_1 l_2 \dot{q}_2 \cos(q_1 - q_2)
$$

Time derivative (note that $`\frac{d}{dt}\cos(q_1 - q_2) = -\sin(q_1 - q_2)(\dot{q}_1 - \dot{q}_2)`$):

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_1} = (m_1 + m_2) l_1^2 \ddot{q}_1 + m_2 l_1 l_2 \ddot{q}_2 \cos(q_1 - q_2) - m_2 l_1 l_2 \dot{q}_2 (\dot{q}_1 - \dot{q}_2) \sin(q_1 - q_2)
$$

$$
\frac{\partial L}{\partial q_1} = -m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \sin(q_1 - q_2) - (m_1 + m_2) g l_1 \sin q_1
$$

Collecting the velocity-dependent terms (factoring out $`\sin(q_1-q_2)`$):

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_1} - \frac{\partial L}{\partial q_1} \ni -m_2 l_1 l_2 \sin(q_1 - q_2)\bigl[\dot{q}_2(\dot{q}_1 - \dot{q}_2) - \dot{q}_1 \dot{q}_2\bigr] = m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_2^2
$$

**Equation of motion for $`q_1`$**:

$$
(m_1 + m_2) l_1^2\thinspace  \ddot{q}_1 + m_2 l_1 l_2 \cos(q_1 - q_2)\thinspace  \ddot{q}_2 + m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_2^2 + (m_1 + m_2) g l_1 \sin q_1 = \tau_1 \qquad (A)
$$

---

**Terms with respect to $`q_2`$**:

$$
\frac{\partial L}{\partial \dot{q}_2} = m_2 l_2^2 \dot{q}_2 + m_2 l_1 l_2 \dot{q}_1 \cos(q_1 - q_2)
$$

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_2} = m_2 l_2^2 \ddot{q}_2 + m_2 l_1 l_2 \ddot{q}_1 \cos(q_1 - q_2) - m_2 l_1 l_2 \dot{q}_1 (\dot{q}_1 - \dot{q}_2) \sin(q_1 - q_2)
$$

$$
\frac{\partial L}{\partial q_2} = m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \sin(q_1 - q_2) - m_2 g l_2 \sin q_2
$$

Collecting the velocity-dependent terms:

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_2} - \frac{\partial L}{\partial q_2} \ni -m_2 l_1 l_2 \sin(q_1 - q_2)\bigl[\dot{q}_1(\dot{q}_1 - \dot{q}_2) + \dot{q}_1 \dot{q}_2\bigr] = -m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_1^2
$$

**Equation of motion for $`q_2`$**:

$$
m_2 l_1 l_2 \cos(q_1 - q_2)\thinspace  \ddot{q}_1 + m_2 l_2^2\thinspace  \ddot{q}_2 - m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_1^2 + m_2 g l_2 \sin q_2 = \tau_2 \qquad (B)
$$

---

#### 4.3.8 Step 7: Matrix Form $`M(q)\ddot{q} + h(q,\dot{q}) = \tau`$

Collecting (A) and (B) into matrix form:

$$
\underbrace{ \begin{bmatrix} (m_1+m_2)\thinspace l_1^2 & m_2\thinspace l_1 l_2 \cos(q_1-q_2)  \cr m_2\thinspace l_1 l_2 \cos(q_1-q_2) & m_2\thinspace l_2^2 \end{bmatrix} }_{M(q)} \begin{bmatrix} \ddot{q}_1  \cr  \ddot{q}_2 \end{bmatrix} + \underbrace{ \begin{bmatrix} m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_2^2 + (m_1+m_2)\thinspace g\thinspace l_1 \sin q_1  \cr -m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_1^2 + m_2\thinspace g\thinspace l_2 \sin q_2 \end{bmatrix} }_{h(q,\dot{q})} = \begin{bmatrix} \tau_1  \cr  \tau_2 \end{bmatrix}
$$

**Components of the inertia matrix $`M(q)`$ (symmetric positive definite)**:

$$
M_{11} = (m_1 + m_2)\thinspace l_1^2, \quad M_{22} = m_2\thinspace l_2^2, \quad M_{12} = M_{21} = m_2\thinspace l_1 l_2 \cos(q_1 - q_2)
$$

Because $`M_{12}`$ depends on the posture $`q_1 - q_2`$, the strength of the inertial coupling between the two links varies with the posture.

**Components of the nonlinear term $`h(q,\dot{q})`$**:

$$
h_1 = m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_2^2 + (m_1+m_2)\thinspace g\thinspace l_1 \sin q_1
$$

$$
h_2 = -m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_1^2 + m_2\thinspace g\thinspace l_2 \sin q_2
$$

The first term of $`h`$ ($`\propto \dot{q}_j^2`$) is the **centrifugal term**, and the second term ($`\propto g \sin q_i`$) is the **gravity term**. In passive walking, we set $`\tau_1 = \tau_2 = 0`$ and integrate numerically.

> **Practical note**: For robot models with many links and multiple masses, products of trigonometric functions and the chain rule become intricately intertwined, making hand calculation impractical. The standard approach is to automatically generate $`M(q)`$ and $`h(q,\dot{q})`$ with symbolic computation tools such as Mathematica or SymPy and then convert them into C++ code.

### 4.4 Application to Bipedal Walking Robots

For a compass-like biped, we define the generalized coordinates as $`q = (x, z, \theta_1, \theta_2)^\top`$ and write out the center-of-mass coordinates of each link in terms of $`q`$. Collecting the equations of motion obtained from the Lagrange equations into their **standard form** gives what is shown in the next section.

---

## 5. Standard Form of the Equations of Motion

The equations of motion of a multi-link system (a robot) are generally expressed in the following standard form:

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^\top \lambda
$$

Meaning of each term:

| Term | Name | Contents |
|----|------|------|
| $`M(q)`$ | Inertia matrix | Symmetric positive-definite matrix representing mass and inertia |
| $`h(q,\dot{q})`$ | Nonlinear term | Vector collecting Coriolis, centrifugal, and gravity forces |
| $`S\thinspace u`$ | Control input term | $`S`$ is the input selection matrix, $`u`$ is the control torque vector |
| $`J^\top\lambda`$ | Constraint force term | Holonomic constraint forces (e.g., ground reaction forces) |

In passive walking (unactuated), $`S\thinspace u = 0`$.

---

## 6. Holonomic Constraints and the Method of Lagrange Multipliers

### 6.1 What Is a Holonomic Constraint?

When a constraint can be expressed in terms of position (and time) alone, it is called a **holonomic constraint**.

Example: when the support-leg tip is fixed to the floor (does not slip), we have $`z = \text{const}`$ → $`\dot{z} = 0`$, and the velocity constraint can be expressed as

$$
J(q)\thinspace \dot{q} = 0
$$

(where $`J`$ is the Jacobian matrix).

### 6.2 Nonholonomic Constraints

When a constraint involves velocity and cannot be integrated, it is called a **nonholonomic constraint**. When the contact point **slips** along an incline (the study by Saka, 2015), this treatment becomes necessary.

### 6.3 The Method of Lagrange Multipliers

To incorporate the holonomic constraint $`J(q)\dot{q} = 0`$ into the equations of motion, we introduce a Lagrange multiplier $`\lambda`$:

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = J^\top\lambda
$$

$$
J(q)\thinspace \ddot{q} = -\dot{J}(q,\dot{q})\thinspace \dot{q}
$$

Eliminating $`\lambda`$ from this system of equations gives

$$
\lambda = \bigl(J M^{-1} J^\top\bigr)^{-1}\bigl(J M^{-1} h + \dot{J}\thinspace \dot{q}\bigr)
$$

$`\lambda`$ corresponds to the ground reaction force (in the normal direction); $`\lambda > 0`$ means the floor is supporting the leg (the leg has not lifted off). If $`\lambda < 0`$, the leg can be judged to be lifting off the floor.

---

## 7. Impact Equations

In passive walking, the velocity changes discontinuously at the instant the swing leg strikes the ground. This instant is modeled as an **inelastic impact**.

### 7.1 Inelastic Impact Model

From conservation of momentum (impulse) before and after impact, the following equation holds:

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_I(q)^\top \lambda_I \qquad (\text{impact equation})
$$

$$
J_I(q)\thinspace \dot{q}^{+} = 0 \qquad (\text{post-impact velocity constraint})
$$

Here the superscripts $`^-`$ and $`^+`$ denote the instants immediately before and immediately after impact, respectively.

Solving the system for $`\lambda_I`$ and $`\dot{q}^+`$:

$$
\lambda_I = -\bigl(J_I M^{-1} J_I^\top\bigr)^{-1} J_I\thinspace \dot{q}^{-}
$$

$$
\dot{q}^{+} = \Bigl(I - M^{-1} J_I^\top \bigl(J_I M^{-1} J_I^\top\bigr)^{-1} J_I\Bigr)\thinspace \dot{q}^{-}
$$

### 7.2 Position Update After Impact

At the moment of impact, the support leg and the swing leg are swapped (leg length $`l`$, incline angle $`\phi`$):

$$
q^+ = \begin{bmatrix} x^- + l\sin\theta_1^- - l\sin\theta_2^-  \cr z^- + l\cos\theta_1^- - l\cos\theta_2^-  \cr \theta_2^-  \cr \theta_1^- \end{bmatrix}
$$

### 7.3 Impact Detection

As the condition for the swing-leg tip to contact the floor, impact is detected at the instant the function

$$
f(\theta_1, \theta_2) := \theta_1 + \theta_2 - 2\phi
$$

crosses zero from the negative direction (and $`\dot{f} > 0`$), where $`\phi`$ is the incline angle.

---

## 8. Methods for Solving Differential Equations

There are mainly four methods for solving the derived equations of motion (differential equations). Here we use **simple harmonic motion**

$$
m\ddot{x} + kx = 0, \qquad \omega_n = \sqrt{\frac{k}{m}} \qquad (\text{simple harmonic motion})
$$

as a common example and explain each method in detail. The initial conditions are $`x(0) = a`$ and $`\dot{x}(0) = 0`$ (zero initial velocity).

---

### 8.1 Quadrature Method

**Key idea**: transform the equation into a form that can be definitely integrated by **separation of variables**, and obtain the solution by direct integration. The simple harmonic system (mass $`m`$, spring constant $`k`$) treated here is shown in the figure below.

![Model of a simple harmonic system (mass m, spring constant k, displacement x)](../figures/quadrature_shm.png)

#### Step 1: Reduction to a First-Order ODE System

Setting $`p = \dot{x}`$, by the chain rule

$$
\ddot{x} = \frac{dp}{dt} = \frac{dp}{dx}\frac{dx}{dt} = p\frac{dp}{dx}
$$

Substituting into the simple harmonic equation $`\ddot{x} + \omega_n^2 x = 0`$:

$$
p\thinspace \frac{dp}{dx} + \omega_n^2 x = 0
$$

#### Step 2: Integrating the $`p`$–$`x`$ Relation

Separate variables on both sides and integrate:

$$
p\thinspace dp = -\omega_n^2 x\thinspace dx \quad\Longrightarrow\quad \frac{p^2}{2} = -\frac{\omega_n^2 x^2}{2} + C_1
$$

Substituting the initial conditions $`x(0)=a`$, $`p(0)=0`$ gives $`C_1 = \dfrac{\omega_n^2 a^2}{2}`$, hence

$$
p^2 = \omega_n^2\bigl(a^2 - x^2\bigr) \quad\Longrightarrow\quad \frac{dx}{dt} = -\omega_n\sqrt{a^2 - x^2}
$$

(The minus sign corresponds to $`x`$ beginning to decrease from $`a`$.)

#### Step 3: Integrating the $`x`$–$`t`$ Relation

Separate variables and integrate once more:

$$
\frac{dx}{\sqrt{a^2 - x^2}} = -\omega_n\thinspace dt
$$

Substituting $`x = a\sin\varphi`$ gives $`dx = a\cos\varphi\thinspace d\varphi`$ and $`\sqrt{a^2-x^2} = a\cos\varphi`$, so

$$
d\varphi = -\omega_n\thinspace dt \quad\Longrightarrow\quad \varphi = -\omega_n t + C_2
$$

From the initial condition $`x(0)=a`$ we have $`\sin\varphi(0)=1`$, i.e., $`C_2 = \dfrac{\pi}{2}`$.

#### Solution (Quadrature Method)

$$
\boxed{x(t) = a\sin\negthinspace \left(-\omega_n t + \frac{\pi}{2}\right) = a\cos\omega_n t}
$$

---

### 8.2 Series Expansion Method

**Key idea**: assume the solution can be expanded as a **power series**, substitute it into the equation, and determine the coefficients successively.

#### Step 1: Assuming a Power Series

$$
x(t) = \sum_{n=0}^{\infty} a_n\thinspace t^n = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + \cdots
$$

The second derivative is

$$
\ddot{x}(t) = \sum_{n=2}^{\infty} n(n-1)\thinspace a_n\thinspace t^{n-2} = 2a_2 + 6a_3 t + 12a_4 t^2 + \cdots
$$

#### Step 2: Substitution into the Equation

Substitute into $`\ddot{x} + \omega_n^2 x = 0`$ and align the exponents (setting $`m = n-2`$ in the first sum):

$$
\sum_{m=0}^{\infty}\bigl[(m+2)(m+1)\thinspace a_{m+2} + \omega_n^2\thinspace a_m\bigr]\thinspace t^m = 0
$$

Since the coefficient of every $`t^m`$ must be zero, we obtain the recurrence relation:

$$
a_{m+2} = -\frac{\omega_n^2}{(m+2)(m+1)}\thinspace a_m
$$

#### Step 3: Determining the Coefficients

From the initial conditions, $`a_0 = x(0) = a`$ and $`a_1 = \dot{x}(0) = 0`$.  
Because $`a_1 = 0`$, all odd-order coefficients are zero ($`a_1 = a_3 = a_5 = \cdots = 0`$).  
Compute the even-order coefficients successively:

$$
a_2 = -\frac{\omega_n^2}{2}\thinspace a, \quad a_4 = \frac{\omega_n^4}{24}\thinspace a, \quad a_6 = -\frac{\omega_n^6}{720}\thinspace a, \quad \ldots
$$

General term:

$$
a_{2k} = \frac{(-1)^k\thinspace \omega_n^{2k}}{(2k)!}\thinspace a
$$

#### Step 4: Correspondence with the Taylor Expansion

Substituting into the power series:

$$
x(t) = a\sum_{k=0}^{\infty} \frac{(-1)^k}{(2k)!}\thinspace (\omega_n t)^{2k}
$$

This coincides with the Taylor expansion of $`\cos`$.

#### Solution (Series Expansion Method)

$$
\boxed{x(t) = a\cos\omega_n t}
$$

> **Relation to the Fourier expansion**: Fourier series and Fourier transforms are in principle the same framework. The Fourier transform is a representation of a function expressed as a Fourier series in the **frequency domain**.

---

### 8.3 Operational Method (Laplace Transform)

**Key idea**: convert the differential equation in the time domain into an algebraic equation via the **Laplace transform**, solve it, and obtain the time-domain solution by the inverse transform.

#### Basic Formulas of the Laplace Transform

$$
\mathcal{L}\bigl\lbrace \dot{f}(t)\bigr\rbrace  = s\thinspace F(s) - f(0)
$$

$$
\mathcal{L}\bigl\lbrace \ddot{f}(t)\bigr\rbrace  = s^2\thinspace F(s) - s\thinspace f(0) - \dot{f}(0)
$$

$$
\mathcal{L}\bigl\lbrace \cos\omega t\bigr\rbrace  = \frac{s}{s^2 + \omega^2}
$$

#### Step 1: Applying the Laplace Transform

Take the Laplace transform of both sides of $`\ddot{x} + \omega_n^2 x = 0`$, with $`X(s) = \mathcal{L}\lbrace x(t)\rbrace `$.  
Substituting the initial conditions $`x(0)=a`$, $`\dot{x}(0)=0`$:

$$
\bigl[s^2 X(s) - sa - 0\bigr] + \omega_n^2\thinspace X(s) = 0
$$

$$
(s^2 + \omega_n^2)\thinspace X(s) = sa
$$

$$
X(s) = \frac{as}{s^2 + \omega_n^2}
$$

The differential equation has been converted into an **algebraic equation**.

#### Step 2: Inverse Laplace Transform

Using the standard formula $`\mathcal{L}^{-1}\negthinspace \left\lbrace \dfrac{s}{s^2+\omega^2}\right\rbrace  = \cos\omega t`$:

$$
x(t) = \mathcal{L}^{-1}\negthinspace \left\lbrace \frac{as}{s^2+\omega_n^2}\right\rbrace  = a\thinspace \mathcal{L}^{-1}\negthinspace \left\lbrace \frac{s}{s^2+\omega_n^2}\right\rbrace 
$$

#### Solution (Operational Method)

$$
\boxed{x(t) = a\cos\omega_n t}
$$

> Because the Laplace transform lets a differential equation be handled as an algebraic equation, it makes computations for linear constant-coefficient systems very convenient. Its application to nonlinear systems, however, is limited.

---

### 8.4 Numerical Analysis (Euler Method, Runge-Kutta Method)

Complex nonlinear differential equations often cannot be solved analytically, so numerical integration is used.

**Forward Euler method** (the simplest example):

$$
x(t + \tau) \approx x(t) + \tau\thinspace  f\bigl(t,\thinspace  x(t)\bigr)
$$

The smaller the time step $`\tau`$, the higher the accuracy, but the greater the computational cost.

The **Dormand-Prince RK45** used in this repository is an adaptive-step control scheme combining fourth- and fifth-order Runge-Kutta methods, and is equivalent to the algorithm behind MATLAB's `ode45`.

| Solver | Order | Characteristics |
|---------|------|------|
| Euler method | 1st order | Simplest, large error |
| RK4 | 4th order | Fixed step, widely used |
| RK45 (Dormand-Prince) | 4th/5th order | Adaptive step, good balance of accuracy and speed |
| `ode23` | 2nd/3rd order | Low accuracy, fast |

---

## 9. Limit-Cycle Walking and Stability

### 9.1 Limit Cycle

The steady-state gait of a walking robot traces a closed orbit (a **limit cycle**) on the phase plane. When the gait naturally converges back to this orbit even after a disturbance is applied, the gait is **asymptotically stable**.

### 9.2 Poincaré Map

The discrete map that describes the state change per step is called the **Poincaré map**:

$$
x_{i+1} = P(x_i)
$$

A steady-state gait corresponds to a fixed point $`x^{\ast} = P(x^{\ast})`$. If the absolute values of all eigenvalues of the Jacobian of this map are less than 1, the steady-state gait is asymptotically stable.

### 9.3 State-Error Transition Function

In the analysis by Asano (2013), the Poincaré map is decomposed into the product of the state-error transition functions of the stance phase and the impact phase:

$$
\Delta\dot{\theta}^+_{i+1} = \bar{Q}\thinspace \bar{R}\thinspace \Delta\dot{\theta}^+_i
$$

- $`\bar{R} = \cos\alpha`$: state-error transition coefficient in the impact phase
- $`\bar{Q}`$: state-error transition coefficient in the stance phase

If $`|\bar{Q}\thinspace \bar{R}| < 1`$, the gait is asymptotically stable. For a passive rimless wheel, $`\bar{Q}\thinspace \bar{R} = \cos^2\alpha`$ always holds.

---

## 10. Structure of the Simulation (Summary)

The simulation loop structure common to all models in this repository is as follows:

```
loop:
    1. Numerically integrate the equations of motion with the ODE solver (RK45)
    2. Monitor for a zero-crossing of the impact detection condition f(θ₁, θ₂)
    3. Impact detected → stop the ODE integration
    4. Solve the impact equations and update the velocities
    5. Swap the support leg and the swing leg (update positions and velocities)
    6. Return to 1
```

If the ground reaction force $`\lambda`$ becomes negative, it is judged as "lift-off" and walking is deemed to have failed. The same applies when the displacement of the dynamic vibration absorber exceeds the allowable range.

---

## References

- **Fumihiko Asano**, "On the Equations of Motion," lecture notes, JAIST, January 2, 2020
- **Toshiaki Saka**, "Research Report for the Graduate Master's Program," JAIST, 2015
- T. McGeer: "Passive dynamic walking," *Int. J. Robotics Research*, 9(2), 62-82, 1990.
- A. Goswami, B. Thuilot, B. Espiau: "A study of the passive gait of a compass-like biped robot," *Int. J. Robotics Research*, 17(12), 1282-1301, 1998.

---

**Next steps**: For details on each research model, please refer to [`01_rimless.md`](01_rimless.md) (rimless wheel), [`02_passive_pointfoot.md`](02_passive_pointfoot.md) (compass-like passive walking with point contact), and so on.
