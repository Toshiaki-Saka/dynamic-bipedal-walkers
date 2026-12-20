# Model 6 — Stair climbing of the kneed underactuated biped

## About this document

This document explains the theory and implementation of `6_Underactuated_Knee_Stairs/`. The robot is identical to model 5; what is added is the staircase, a foothold planner, and gaits for steps that gain height.

**This model does not reproduce a particular paper; it is an extension made in this repository.** The robot, the impact model and the idea of three control phases follow reference [3] (Oshima), but the stair gait and its parameters were found numerically here. Reference [3] does not contain stair-climbing results.

Reading [`05_underactuated_knee.md`](05_underactuated_knee.md) first is recommended.

---

## 1. Why the level gait cannot climb stairs

Compared with the gait of model 5, climbing needs three things.

1. **Potential energy** — each step requires the work $`m_{\mathrm{all}}\thinspace g H`$ (about 13.7 J for a total mass of 14 kg and $`H=0.1`$ m).
2. **Coping with the backward reaction** — there is no ankle torque, so the ground reaction passes through the contact point. Right after the foot lands on the next tread the center of mass is behind the contact point, and merely extending the front leg pushes the body backward. Forward speed and the push-off of the rear leg during double support must carry the center of mass past the contact point.
3. **Foot clearance** — on the stairs the swing foot rises by two risers ($`2H`$) in one step. In this robot $`R=L_1`$, so the center of the foot arc lies at the knee and bending the knee does not lift the foot circle. The hip has to raise the thigh, and the knee has to fold the finite foot away from the edge of the step.

---

## 2. Dynamics

### 2.1 Coordinates and equations of motion

The implementation uses six generalized coordinates: the position of the stance-leg tip and the absolute angles of the four links measured from the vertical.

$$
q = \begin{bmatrix} x & y & \theta_1 & \theta_2 & \theta_3 & \theta_4 \end{bmatrix}^{\top}
$$

$`\theta_1, \theta_2`$ are the stance shank and thigh, $`\theta_3, \theta_4`$ the swing thigh and shank. The equations of motion and the constraint are

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^{\top}\lambda , \qquad J(q)\thinspace \ddot{q} + \dot{J}(q,\dot{q})\thinspace \dot{q} = 0 \qquad (6.1)
$$

where $`u`$ holds the stance-knee, hip and swing-knee torques. $`M, h, J`$ are the same expressions as in model 5. **The step height appears explicitly neither in the equations of motion nor in the impact equations**, because the rolling constraint does not depend on the height of the ground. It enters through the posture in which the foot lands.

Single support has two rolling constraints, hence four degrees of freedom and three inputs: one degree of underactuation.

### 2.2 Finite foot

Model 5 does not limit the length of the foot arc. On stairs it is essential whether the toe hits the next riser, so the arc is limited to $`\pm 0.45`$ rad about the shank axis and the following is checked at all times.

- The contact point of the stance leg stays on the arc ($`|\theta_1| \le 0.45`$)
- The swing foot and shank do not cut into the stairs (otherwise: a trip)
- The toe of the stance leg does not cut into the next riser
- The normal force at the stance foot is positive
- The knee flexion stays between $`-0.05`$ and $`2.4`$ rad

If any of these is violated the simulation stops and reports a failure. **It never walks on through a trip.**

---

## 3. Foothold planner

By the rolling constraint, $`x_c - R\thinspace \theta_1`$ is constant during a step, $`x_c`$ being the contact point of the stance leg. If all joints have settled at their targets before touchdown, the landing posture alone decides where the foot lands. Given the stance-knee angle $`\kappa_s`$ and the swing-knee angle $`\kappa_l`$ at touchdown,

$$
\begin{bmatrix} x_c + R\thinspace (\theta_1 - \theta_{1,0}) + L_2 (\sin\theta_2 - \sin\theta_3) \cr L_2 (\cos\theta_2 - \cos\theta_3) \end{bmatrix} = \begin{bmatrix} x_{\mathrm{land}} \cr H \end{bmatrix}, \qquad \theta_1 = \theta_2 + \kappa_s \qquad (6.2)
$$

is solved for $`\theta_2, \theta_3`$ by Newton's method, which gives the target hip angle $`\theta_2-\theta_3`$ (written here for $`R = L_1`$; the code handles general $`R`$). $`\theta_{1,0}`$ is the value at the start of the step.

The foot therefore lands at the same position on every tread and errors do not accumulate over the stairs. The landing posture is also the same at every step. Settling the outputs before touchdown to fix the impact posture is an idea shared with virtual constraints and hybrid zero dynamics [5]: the variation of the state after the impact is reduced to one degree of freedom, the forward speed.

---

## 4. Control law

The three control phases of model 5 are kept.

| Phase | Support | Input |
|---|---|---|
| I | Double | $`u = 0`$ (free joints) |
| II | Double | Constant torques $`u = (u_1, u_2, u_3)`$ (push-off of the rear leg) |
| III | Single | Trajectory tracking by input–output linearization + PD |

Phase I changes to II at $`T_1`$, and II to III at $`T_2`$. If the normal force at the rear foot reaches zero earlier, the foot lifts off and phase III starts at that moment. If the rear-foot impulse at touchdown is negative, the step starts directly in phase III (the criterion of reference [3]).

The outputs in phase III are $`y = (\theta_1-\theta_2,\thinspace \theta_2-\theta_3,\thinspace \theta_3-\theta_4)`$, with

$$
u = A^{-1}(v + B), \qquad v = \ddot{y}_d + K_D(\dot{y}_d - \dot{y}) + K_P(y_d - y) \qquad (6.3)
$$

The reference $`y_d`$ is a 5th-order polynomial that starts from the angles and angular velocities at the beginning of phase III and comes to rest at the target posture. A flexion that moves the toe out of the way is added to the swing knee:

$$
\Delta y_{d,3} = -64\thinspace \kappa_b\thinspace s^3 (1-s)^3, \qquad s = t/T_{\mathrm{swing}} \qquad (6.4)
$$

The control differs from model 5 as follows.

- Hip in phase II: trajectory tracking in model 5, constant torque here
- Initial velocity of the 5th-order polynomial: zero in model 5, the actual angular velocity here (reduces the torque jump at the switch)
- Swing-knee flexion (6.4): added here

### 4.1 Types of step

Steps start from different postures, so each type has its own parameters.

| Name | Previous step → this step | Situation |
|---|---|---|
| `flat` | level → level | Floor |
| `enter` | level → up | Placing a foot on the first tread |
| `climb` | up → up | On the stairs |
| `leave` | up → level | Bringing both feet to the top |

The values are in `gait_table.hpp`. They were found by a numerical search with an evolution strategy (CMA-ES), raising the step height gradually from level ground. The objective contained completion, tripping, required friction, peak torque, and periodicity on the stairs. **They are one working gait, with no claim of optimality.**

---

## 5. Results

The default course has riser $`H=0.10`$ m, tread $`D=0.50`$ m and six steps. The robot starts from rest in the same posture as model 5 and walks from the floor over the stairs onto the level top.

![Snapshots of stair climbing](../figures/stairs_strobe.png)

Red and blue are the two legs; the dashed line is the path of the hip.

![Time series](../figures/stairs_timeseries.png)

From top to bottom: relative joint angles, torques, normal forces, distance between the swing leg and the stairs, and mechanical energy.

### 5.1 Gait on the stairs

| Quantity | Steady value on the stairs |
|---|---|
| Step period | 0.860 s |
| Double support | 0.086 s |
| Forward hip speed right after touchdown | 0.814 m/s |
| Required friction coefficient | 0.35 |
| Peak torque | 21 N·m (30 N·m over the whole course, in the step onto the top) |
| Mechanical energy gained per step | 13.73 J (equal to $`m_{\mathrm{all}}\thinspace gH`$) |

- From the second step on the stairs the period is nearly constant. On a 40-step staircase the deviation of the speed from its steady value shrinks by a factor of about 0.38 per step: the motion converges to a stable periodic gait.
- The rear-foot impulse is positive at every touchdown, so double support occurs. In control phase II the normal force at the rear foot rises to about 280 N (about twice the body weight); this is the push-off.
- Energy is supplied from the end of double support through the first half of single support, while the stance knee extends.

### 5.2 Range of stairs

Risers completed with the same gait parameters when only the dimensions are changed (5 mm grid, six steps):

| Tread [m] | Completed risers [m] |
|---|---|
| 0.45 | 0.070 – 0.100 |
| 0.50 | 0.070 – 0.110 |
| 0.52 | 0.075 – 0.115 |
| 0.55 | 0.095 – 0.120 |

Above the range, mostly the forward speed is insufficient to carry the center of mass past the contact point. **Lower risers fail as well**: the input meant for lifting is excessive and the foot rolls to the end of its arc. An approach (`--approach`) of one step or less also fails.

### 5.3 Checks

| Item | Result |
|---|---|
| Energy change minus joint work within each phase | At most 0.017 J (total work 87 J; decreases with a finer step, i.e. mainly the quadrature error of the check) |
| Velocity error of the rolling constraint | At most $`2\times10^{-7}`$ m/s |
| Error from the planned foothold | At most $`1\times10^{-6}`$ m |
| Energy change at impact | Negative at every step (never a gain) |

---

## 6. Code correspondence

| Item | File | Function / type |
|---|---|---|
| Robot parameters, state, gait-parameter type | `parameter.hpp` | `GaitParam` |
| Gait-parameter values, default stairs | `gait_table.hpp` | `defaultScenario()` |
| Staircase geometry | `terrain.hpp` | `Stairs` |
| Kinematics, clearance | `gait.hpp` | `pose()`, `legClearance()` |
| Foothold planner (6.2) | `gait.hpp` | `planStep()` |
| Reference trajectories (6.4) | `gait.hpp` | `quintic()`, `bump()` |
| Equations of motion (6.1), control law (6.3) | `dynamics.hpp` | `evaluate()` |
| Impact and exchange of the legs | `change_stairs.hpp` | `impact()` |
| Phase switching, touchdown detection, failure checks | `simulation.hpp` | `simulate()` |
| Inertia matrix, nonlinear terms, Jacobians | `get_M.hpp`, `get_h.hpp`, `jacobians.hpp` | Same as model 5 |

The times of touchdown and lift-off are located by bisection (model 5 uses the end of the step in which the sign change was detected).

### Output files

| File | Contents |
|---|---|
| `result.csv` | Time and state (same columns as model 5) |
| `input.csv` | Joint torques |
| `lambda.csv` | Ground reactions (`l1,l2`: stance foot horizontal / vertical, `l3,l4`: rear foot) |
| `phase.csv` | Step number, control phase (1–3), tread height, clearance, mechanical energy |
| `steps.csv` | Period, speed, required friction, impulses etc. of each step |
| `terrain.csv` | Staircase geometry |

---

## 7. Running

```bash
cd 6_Underactuated_Knee_Stairs
cmake -S . -B build
cmake --build build --config Release
./build/stair_walker                                   # default stairs
./build/stair_walker --rise 0.09 --tread 0.5 --steps 8 # other stairs
python3 analyze.py                                     # plots and animation
python3 analyze.py --save out --gif                    # write images and a GIF
```

If the robot trips or falls, the exit code is 1 and the CSV files contain the motion up to that moment.

---

## 8. Limitations and room for extension

- Planar model in the sagittal plane without a torso (the mass is concentrated at the hip).
- The contacts are assumed not to slip. The friction coefficient this requires is given in the `mu` column of `steps.csv`.
- No limit is imposed on the joint torques.
- The stairs are uniform and known; disturbances and sensor errors are not considered.
- The range of stairs is limited as shown above. Other dimensions need a new search for gait parameters.
- Descending is not covered.

---

## 9. References

- [3] Masataka Oshima (2013): "Dynamic-walking analysis of an underactuated biped robot generating a double-support phase, and a study on falling" (in Japanese), Master's thesis, JAIST. <https://hdl.handle.net/10119/11305>
- [5] E. R. Westervelt, J. W. Grizzle, D. E. Koditschek (2003): "Hybrid Zero Dynamics of Planar Biped Walkers", *IEEE Transactions on Automatic Control*, **48**(1), 42–56. <https://repository.upenn.edu/ese_papers/127>
