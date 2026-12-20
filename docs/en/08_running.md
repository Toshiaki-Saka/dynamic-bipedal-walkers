# Model 8 — Running of the Biped Robot

## About this document

This document explains the theory and implementation of `8_Underactuated_Knee_Running/`. Based on model 7 (the biped with a torso and two arms), it simulates **running, a gait with a flight phase in which both feet are off the ground**.

**This model does not reproduce a particular paper; it is an extension made in this repository.** The idea of treating the stance leg as a spring follows the spring-mass model of Blickhan [7], and the idea of regulating the forward speed by foot placement follows the running robots of Raibert [8].

We recommend reading [`07_arm_swing.md`](07_arm_swing.md) first.

---

## 1. Summary of the results

The default target speed is 3.0 m/s (10.8 km/h). It can be set from 2.5 to 3.5 m/s.

| Quantity | 2.5 m/s | 3.0 m/s | 3.5 m/s |
|---|---|---|---|
| Actual speed [m/s] | 2.50 | 3.00 | 3.50 |
| Step time [s] | 0.264 | 0.247 | 0.245 |
| Step length [m] | 0.66 | 0.74 | 0.86 |
| Stance time [s] | 0.149 | 0.130 | 0.121 |
| Flight time [s] | 0.114 | 0.117 | 0.124 |
| Peak vertical force / weight | 2.2 | 2.5 | 2.7 |
| Largest joint torque [N·m] | 44 | 48 | 57 |
| Cost of transport (CoT) | 0.42 | 0.43 | 0.45 |

At every speed both feet are off the ground for 40 to 50 % of each step.

![Snapshots](../figures/running_strobe.png)

---

## 2. Robot — why the foot is smaller

Leg lengths, masses, torso and arms are those of model 7. **Only the radius of the foot arc is changed, from 0.5 m to 0.15 m** (and the range of the arc from $`\pm 0.45`$ rad to $`\pm 0.9`$ rad).

In models 5 to 7 the arc radius $`R`$ equals the shank length $`L_1`$, so the centre of the arc is the knee. On the ground the centre of the arc is always at height $`R`$, which means that the knee stays 0.5 m high however much it bends. The leg cannot shorten, so it cannot sink in after touchdown and rebound as running requires. Indeed, the gait searches made with the original foot found no gait that kept running.

With $`R < L_1`$ the height of the knee is $`R + (L_1 - R)\cos\theta_1`$. It changes with the inclination of the shank, and the leg can change its length.

---

## 3. Dynamics

One step consists of the following phases.

| Phase | Contact | Ends when |
|---|---|---|
| 1. Flexion | One foot rolls without slip | the knee stops flexing |
| 2. Extension | Same | the vertical force reaches 0 (takeoff) |
| 3. Flight | None | the leading foot reaches the ground (touchdown) |

There is no double support.

On the ground

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^{\top}\lambda , \qquad J(q)\thinspace \ddot{q} + \dot{J}(q,\dot{q})\thinspace \dot{q} = 0 \qquad (8.1)
$$

and in flight

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u \qquad (8.2)
$$

with the same $`M, h`$ as model 7. In flight gravity is the only external force, so the centre of mass (CoM) follows a parabola and the angular momentum about it is conserved. No joint motion can change either.

Touchdown is a perfectly inelastic impact that constrains only the landing foot.

$$
\dot{q}^{+} = \dot{q}^{-} - M^{-1}J^{\top}(J M^{-1} J^{\top})^{-1} J\thinspace \dot{q}^{-} \qquad (8.3)
$$

Leg 1 of the state is the stance leg on the ground and the leg that lands next in flight. Legs and arms are relabelled at takeoff.

---

## 4. Control law

### 4.1 Stance knee — a virtual spring

The stance knee torque is a spring and damper acting on the knee flexion $`\kappa = \theta_1 - \theta_2`$.

$$
u_{\mathrm{knee}} = -K\thinspace (\kappa - \kappa_0) - D\thinspace \dot{\kappa} \qquad (8.4)
$$

The stiffness $`K`$ is $`K_1`$ during flexion and changes to $`K_2`$ within 0.03 s when extension begins. With $`K_2 > K_1`$ the leg does more work while extending than it absorbed while shortening, which makes up for the energy lost at impact and elsewhere. There is no physical spring; the motor is controlled to behave like one.

### 4.2 Other joints

As in model 7, 5th-order polynomial references are tracked by input-output linearization and PD control.

- **Stance** (5 outputs, 5 torques without the stance knee): thigh and knee of the swing leg, torso lean, both arms
- **Flight** (6 outputs, 6 torques): thigh and knee of both legs, both arms

Because angular momentum is conserved in flight, the torso lean cannot be controlled as well. The reaction to the exchange of the legs appears in the torso, and the hip torque of the next stance brings it back.

### 4.3 Speed regulation

Once per step, the difference between the CoM speed at takeoff $`v`$ and the target speed $`v_d`$ adjusts the next landing posture and push-off.

$$
\theta_{\mathrm{land}} = \theta_0 - k_{\theta}\thinspace (v - v_d), \qquad K_2 = K_{2,0} - k_K\thinspace (v - v_d) \qquad (8.5)
$$

If the robot is too fast, the foot lands further ahead and brakes; if it is too slow, the foot lands further back and the robot accelerates.

---

## 5. How the gait parameters were found

Gaits for 2.5, 3.0 and 3.5 m/s were found with an evolution strategy (CMA-ES); speeds in between are interpolated linearly. The cost function contains the CoT, the deviation from the target speed, tripping, required friction, torque, periodicity and the moment about the vertical axis, which depends on the arm swing. A penalty favours flight times of at least 0.10 s.

The first search used a single starting condition. It gave gaits that ran for 60 steps but fell when the starting speed was slightly different. The cost function therefore requires the robot **to keep running from five starting conditions with different speeds and heights**. The resulting gaits recover from the disturbances listed in the next section. They are examples of gaits that work, not proven optima.

---

## 6. Detailed results

![Time series](../figures/running_timeseries.png)

The robot starts at 2.2 m/s and accelerates to 3.0 m/s. Grey marks flight. From top: joint angles, leg torques, ground reaction force, CoM height and forward speed of the CoM.

- The target speed is reached in about 8 steps, and the same motion repeats afterwards.
- The CoM is lowest a little before the middle of stance (at about 37 % of it) and highest in flight. In walking, where the stance leg acts like a strut, it is highest in the middle of single support instead.
- The horizontal force brakes in the first half of stance and accelerates in the second.

### 6.1 Stability (target 3.0 m/s, 60 steps)

| Starting condition | Range in which the robot kept running (grid) |
|---|---|
| Starting speed | 2.0 – 4.0 m/s (every 0.25 m/s, foot height 4.5 cm) |
| Starting height of the foot | 5.5 – 25.5 cm (every 5 cm, speed 3.0 m/s) |

Within this range every start converges to the same periodic motion. Without the foot placement feedback $`k_{\theta}`$ the robot fails by step 24 even when started close to the steady state. Without $`k_K`$ alone it keeps running under this condition. The robot cannot start from rest.

### 6.2 Effect of the arm swing (target 3.0 m/s)

| Arm amplitude [rad] | Vertical-axis moment, RMS [N·m] | CoT |
|---|---|---|
| −0.27 (together with the leg) | 4.03 | 0.427 |
| 0 (fixed) | 2.25 | 0.409 |
| +0.27 (opposite to the leg, default) | 0.66 | 0.426 |
| +0.60 | 2.03 | 0.507 |

The twisting moment needed at the stance foot is about 70 % smaller than with fixed arms. Running swings the legs fast, so the moment with fixed arms is itself larger than in walking (0.78 N·m in model 7). In exchange, the work of moving the arms raises the CoT by about 4 %.

These values assume that the heading of the body does not change. In flight the ground cannot supply any moment, so a real body would twist to some extent. That twist is computed in [model 9](09_running_3d.md).

### 6.3 Verification

| Item | Result |
|---|---|
| CoM velocity in flight versus a parabola | at most $`1\times10^{-11}`$ m/s |
| Change of the angular momentum in flight | at most $`5\times10^{-12}`$ kg·m²/s |
| Velocity error of the rolling constraint | at most $`6\times10^{-13}`$ m/s |
| Energy and CoM velocity before and after relabelling | difference at most $`3\times10^{-13}`$ |
| Joint power versus rate of change of energy (unconstrained, 200 random states) | relative difference at most $`2\times10^{-6}`$ |
| Energy change at touchdown | negative in every step (about 1.3 J lost in steady running) |
| Change of speed per step at the 60th step | at most $`2\times10^{-12}`$ m/s |
| Change of the CoT when the largest step goes from 1 ms to 0.25 ms | at most 0.02 % |

---

## 7. Code map

| Item | File | Function / type |
|---|---|---|
| Robot parameters and state | `parameter.hpp` | `RunParam` |
| Gait parameter values and interpolation | `gait_table.hpp` | `gaitFor()` |
| Inertia matrix, CoM, energy | `body.hpp` | `get_M()`, `get_h()`, `comVelocity()` |
| Kinematics, references | `gait.hpp` | `pose()`, `outputMatrix()`, `quintic()` |
| Equations of motion (8.1)(8.2), control law | `dynamics.hpp` | `evaluate()` |
| Knee spring (8.4) | `dynamics.hpp` | `kneeSpring()` |
| Touchdown (8.3), relabelling | `change.hpp` | `impact()`, `exchange()` |
| Phase switching, failure checks | `simulation.hpp` | `simulate()` |

### Output files

| File | Content |
|---|---|
| `result.csv` | Time and state (18 columns) |
| `input.csv` | Joint torques |
| `lambda.csv` | Ground reaction force (`l1`: horizontal, `l2`: vertical) |
| `phase.csv` | Step number, phase (1–3), body side of leg 1, foot heights, energy, CoM position and velocity |
| `steps.csv` | Period, speed, stance time, flight time, peak force, CoT and so on for each step |

---

## 8. Running the program

```bash
cd 8_Underactuated_Knee_Running
cmake -S . -B build
cmake --build build --config Release
./build/biped_runner                        # 3.0 m/s
./build/biped_runner --speed 3.5 --steps 40 # 40 steps at 3.5 m/s
./build/biped_runner --v0 2.2               # start at 2.2 m/s and accelerate
python3 analyze.py                          # plots and animation
```

When the robot trips or falls, the exit code is 1 and the CSV files hold the motion up to that moment.

---

## 9. Limitations and possible extensions

- The model is planar. Lateral stability and twisting of the body are not modelled (see [model 9](09_running_3d.md)).
- The run starts in the air. Starting from rest, the transition from walking to running, and stopping are not covered.
- The torso leans further than its target, to around 30°, which is more than a human jogger.
- The foot is assumed not to slip. The required friction coefficient is about 0.4 while the vertical force exceeds 10 % of the weight.
- Joint torque and power are not limited (the largest values at 3.0 m/s are 48 N·m and 330 W).
- The step rate, about 240 per minute, is higher than that of a human jogger.

---

## 10. References

- [7] R. Blickhan (1989): "The spring-mass model for running and hopping", *Journal of Biomechanics*, **22**(11–12), 1217–1227.
- [8] M. H. Raibert (1986): *Legged Robots That Balance*, MIT Press.
