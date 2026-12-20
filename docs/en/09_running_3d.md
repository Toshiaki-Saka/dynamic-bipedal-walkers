# Model 9 — Running in Three Dimensions

## About this document

This document explains the theory and implementation of `9_Running_3D/`. It **extends model 8 (running in the sagittal plane) to three dimensions**, including lateral balance and the yaw and roll of the body.

**This model does not reproduce a particular paper; it is an extension made in this repository.** As in model 8, the idea of regulating the velocity by foot placement follows the running robots of Raibert [8].

We recommend reading [`08_running.md`](08_running.md) first.

---

## 1. Summary of the results

The default target speed is 3.0 m/s. It can be set from 2.5 to 3.1 m/s.

| Quantity | Target 2.5 m/s | Target 3.0 m/s | Target 3.1 m/s |
|---|---|---|---|
| Actual speed [m/s] | 2.37 | 3.02 | 3.15 |
| Step time [s] | 0.237 | 0.230 | 0.230 |
| Flight time [s] | 0.110 | 0.117 | 0.120 |
| Peak vertical force / weight | 2.5 | 2.8 | 2.9 |
| Largest joint torque [N·m] | 50 | 53 | 56 |
| Cost of transport (CoT) | 0.49 | 0.49 | 0.49 |
| Yaw range of the torso [deg] | 4.5 | 2.8 | 3.1 |
| Largest roll of the torso [deg] | 4.8 | 3.8 | 3.7 |

- When pushed sideways, the robot recovers by changing where it places its feet (section 6.1).
- Swinging the arms reduces the yaw range of the body to about 1/11 of that with fixed arms (section 6.2).

![Postures from three directions](../figures/running3d_views.png)

Red is the left side, blue the right side.

---

## 2. Robot and coordinates

Leg lengths, masses, foot radius, torso and arms are those of model 8. The following is added.

- Lateral positions of the hips (8 cm from the centre) and shoulders (18 cm)
- The width of the torso, and roll and yaw moments of inertia of the torso, pelvis, arms and legs
- Three actuated axes at each hip; model 8 had only the fore-aft one. Knees and shoulders keep one axis
- The sole is a sphere of radius $`R`$

$`x`$ points forward, $`y`$ to the left and $`z`$ up. The orientation of each link is given by absolute yaw, roll and pitch angles.

$$
R_i = R_z(\alpha_i)\thinspace R_x(\beta_i)\thinspace R_y(\theta_i) \qquad (9.1)
$$

Thigh and shank share yaw and roll, and so do the torso and both arms. The pitch angles have the same meaning as the angles of model 8. This representation breaks down at a roll of 90°, but the body rolls only by a few degrees when running.

There are 16 degrees of freedom: 3 for the position of the tip of leg 1, 4 for each leg, 3 for the torso and 2 for the arms. There are 10 torques: 2 at the knees, 6 at the hips and 2 at the shoulders.

---

## 3. Dynamics

The phases (flexion, extension, flight) and their transitions are those of model 8.

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S(q)\thinspace u + J(q)^{\top}\lambda , \qquad J(q)\thinspace \ddot{q} + \dot{J}(q,\dot{q})\thinspace \dot{q} = 0 \qquad (9.2)
$$

There are four constraints on the ground: the contact point does not move (3 components) and the foot does not turn about the vertical axis. $`\lambda`$ holds the three components of the ground force and the moment about the vertical axis. In flight $`\lambda = 0`$.

Touchdown is a perfectly inelastic impact with these four constraints. Legs and arms are relabelled at takeoff.

---

## 4. Control law

The spring of the stance knee, the 5th-order polynomial references and the regulation of the forward speed are those of model 8.

- **Stance** (12 degrees of freedom, 10 torques): the three hip torques of the stance leg control yaw, roll and pitch of the torso, and six other torques control the swing leg and the arms. The knee acts as a spring.
- **Flight** (16 degrees of freedom, 10 torques): both legs (yaw, roll, thigh, knee) and both arms are controlled. Because angular momentum is conserved, the orientation of the torso cannot be controlled; the next stance corrects it.

### Lateral balance

Once per step, the lateral velocity $`v_y`$ and position $`y`$ of the CoM at takeoff determine the roll angle of the leg that lands next.

$$
\beta_{\mathrm{land}} = \sigma\thinspace \beta_0 + k_v\thinspace v_y + k_y\thinspace y \qquad (9.3)
$$

$`\sigma`$ is +1 for the left leg and −1 for the right leg. If the body drifts to the left, the foot lands further to the left and the ground pushes the body back to the right. This is the same idea as the fore-aft rule (8.5). The $`k_y`$ term brings the path itself back to $`y = 0`$.

---

## 5. How the gait parameters were found

The 3.0 m/s gait of model 8, completed with values for the lateral motion, ran for 60 steps even before tuning. However, the body yawed through a total of 70° and the CoT was 0.83. CMA-ES started from there. The cost function uses seven runs, with different starting speeds and heights and with pushes from the side.

The search was stopped after about 40 generations, when the cost had almost stopped improving. The result is an example of a gait that works, not a proven optimum. There is a single set of parameters, used for all target speeds, so the actual speed differs from the target by up to 0.13 m/s.

---

## 6. Detailed results

![Time series](../figures/running3d_timeseries.png)

The robot is pushed to the left with 9 N·s at the takeoff of step 8. Grey marks flight.

### 6.1 Stability (target 3.0 m/s, 60 steps)

| Condition | Range in which the robot kept running (grid) |
|---|---|
| Starting speed | 2.5 – 4.25 m/s (every 0.25 m/s) |
| Starting height of the foot | 3 – 20.5 cm (every 2.5 cm) |
| Push towards the side of the next landing foot | up to 13.5 N·s (every 1.5 N·s) |
| Push away from that side | up to 9 N·s (same) |

9 N·s changes the lateral velocity of the whole body by 0.64 m/s. When pushed towards the side of the next landing foot, the robot can simply move that foot outwards. When pushed the other way, the foot has to land inwards, and the tolerable push is smaller.

In the example the body is displaced by up to 60 cm to the left and is back on its line about 30 steps after the push.

Removing feedback terms has the following effect.

| Term removed | Result |
|---|---|
| $`k_v`$ (lateral velocity) | the legs collide at step 54 |
| $`k_y`$ (lateral position) | keeps running, with the path offset by 0.3 cm to the right |
| $`k_{\theta}`$ (forward speed) | fails at step 20 |

### 6.2 Role of the arm swing (target 3.0 m/s)

| Arm amplitude [rad] | Yaw range [deg] | Largest twisting moment at the foot [N·m] | CoT |
|---|---|---|---|
| −0.38 (together with the leg) | 47.5 | 36.3 | 0.814 |
| 0 (fixed) | 32.4 | 21.6 | 0.604 |
| +0.20 | 14.6 | 10.5 | 0.519 |
| +0.38 (opposite to the leg, default) | 2.8 | 2.2 | 0.486 |
| +0.55 | 9.9 | 7.3 | 0.548 |

Model 8 assumed a fixed heading and could not tell how far the body twists. In three dimensions the body yaws through a total of 32° with fixed arms, and through only 3° when the arms swing opposite to the legs.

**The effect on the CoT is the reverse of model 8.** There, swinging the arms raised the CoT by about 4 %; here it lowers it by about 20 %. The likely reason is that in three dimensions, with fixed arms, work is also needed to stop and reverse the twist of the body.

However, the other parameters were tuned with swinging arms. Tuning them again for fixed arms might make the difference smaller.

### 6.3 Verification

| Item | Result |
|---|---|
| $`M`$, $`h`$ and rolling constraint versus model 8 without lateral motion (200 random states) | difference at most $`6\times10^{-14}`$ |
| CoM velocity in flight versus a parabola | at most $`3\times10^{-11}`$ m/s |
| Change of the angular momentum (3 components) in flight | at most $`1\times10^{-10}`$ kg·m²/s |
| Velocity of the contact point and yaw rate of the foot (constraint error) | at most $`4\times10^{-13}`$ |
| Energy and angular momentum before and after relabelling | difference at most $`6\times10^{-14}`$ |
| Energy change at touchdown | negative in every step (about 1.2 J lost in steady running) |
| Change of speed at step 300 (versus two steps earlier) | at most $`1\times10^{-12}`$ m/s |
| Effect of reducing the largest step from 1 ms to 0.5 ms | none in speed, CoT, force and so on printed to 4 digits |

The agreement with model 8 was checked for the terms of the equations of motion. The control parameters differ, so the running results themselves are not the same.

---

## 7. Code map

| Item | File | Function / type |
|---|---|---|
| Robot parameters and state | `parameter.hpp` | `Coord`, `RunParam` |
| Gait parameter values | `gait_table.hpp` | `gaitFor()` |
| Kinematics (9.1), Jacobians | `body.hpp` | `Kin` |
| $`M, h, S, J`$ | `body.hpp` | `massMatrix()`, `torqueMatrix()`, `contact()` |
| CoM, angular momentum, energy | `body.hpp` | `comPosition()`, `angularMomentum()`, `energy()` |
| References | `gait.hpp` | `outputMatrix()`, `quintic()` |
| Equations of motion (9.2), control law | `dynamics.hpp` | `evaluate()` |
| Lateral foot placement (9.3) | `dynamics.hpp` | `landingRoll()` |
| Touchdown, relabelling | `change.hpp` | `impact()`, `exchange()` |
| Phase switching, failure checks | `simulation.hpp` | `simulate()` |

### Output files

| File | Content |
|---|---|
| `result.csv` | Time and state (32 columns, in the order of `Coord` in `parameter.hpp`) |
| `input.csv` | Joint torques |
| `lambda.csv` | Ground force (`fx`, `fy`, `fz`) and moment about the vertical axis (`mz`) |
| `phase.csv` | Step number, phase, body side of leg 1, foot heights, energy, CoM position and velocity, angular momentum |
| `links.csv` | 3D positions of the joints, hands and feet |
| `steps.csv` | Period, speed, flight time, CoT, yaw, roll, lateral foot position and so on for each step |

---

## 8. Running the program

```bash
cd 9_Running_3D
cmake -S . -B build
cmake --build build --config Release
./build/biped_runner_3d                       # 3.0 m/s
./build/biped_runner_3d --push 9 --steps 40   # push to the left at the takeoff of step 8
./build/biped_runner_3d --arm 0               # hold the arms still
python3 analyze.py                            # plots and 3D animation
```

When the robot trips or falls, the exit code is 1 and the CSV files hold the motion up to that moment.

---

## 9. Limitations and possible extensions

- **The foot is assumed not to turn on the floor.** If a foot 10 cm wide touches along a line, the friction coefficient needed against twisting exceeds 1 for about 20 % of the stance time, always while the vertical force is below 20 % of the weight. A real foot would turn slightly there.
- The foot is also assumed not to slip. While the vertical force exceeds 10 % of the weight, the required friction coefficient is about 0.26 at 3.0 m/s and about 0.51 at 2.5 m/s.
- The robot only runs straight ahead. Turning, starting from rest and stopping are not covered.
- The sole is a sphere and there is no ankle.
- The torso leans forward by about 25 to 32°, more than a human jogger.
- The step rate, about 260 per minute, is higher than that of a human jogger.
- Joint torque and power are not limited (the largest values at 3.0 m/s are 53 N·m and 380 W).
- Collisions between the legs are detected, but not those of the arms with the torso or legs.

---

## 10. References

- [8] M. H. Raibert (1986): *Legged Robots That Balance*, MIT Press.
