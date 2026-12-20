# Model 10 — Backflip on the Spot

## About this document

This document explains the theory and implementation of `10_Backflip_3D/`. The robot of model 9 (running in three dimensions) starts from standing, **performs one backward somersault on the spot, lands on both feet and stands still again**.

**This model is an extension made in this repository.** It is inspired by the backflips shown by the Atlas robot of Boston Dynamics, but it reproduces neither that robot nor its controller and is not affiliated with the company.

We recommend reading [`09_running_3d.md`](09_running_3d.md) first.

---

## 1. Summary of the results

| Quantity | Value |
|---|---|
| Flight time [s] | 0.53 |
| Rise of the CoM above standing [cm] | 18 |
| Fastest rotation of the torso [deg/s] | 900 |
| Displacement of the feet at the landing [cm] | 1.1 backward |
| Gap between the body (without the feet) and the floor in flight [cm] | 40 |
| Peak vertical force / weight (takeoff / just after landing) | 4.2 / 3.2 |
| Largest joint torque [N·m] | 96 |
| Largest joint power [W] | 1490 |

![Snapshots](../figures/backflip_snapshots.png)

Postures seen from the side, in order of time from left to right. The robot faces right and the black dot is the CoM. In reality all of this happens in the same place.

---

## 2. Robot

Leg lengths, masses, moments of inertia, torso and arms are those of model 9. **Only the feet are different: the sole is flat instead of a sphere of 15 cm radius, and the ankles are actuated.** With spherical feet the robot could not stand still.

- The sole extends 15 cm forward and 8 cm backward from the ankle and is 8 cm wide. The ankle is 4 cm above the sole.
- The mass of a foot is included in the shank.
- Each ankle has two actuated axes, fore-aft and sideways. Their torque is limited so that the centre of pressure (CoP) stays inside the sole.
- Joint torques are limited to 120 N·m.

In flight there are 16 degrees of freedom. With both feet on the floor the positions of the ankles and the headings of the feet are fixed, which leaves 8. Pitch angles are not wrapped after a full turn. The orientation angles of model 9 remain valid for any pitch.

---

## 3. Dynamics

Each foot on the floor fixes the position of its ankle (3 components) and its rotation about the vertical axis. The two feet can leave and touch the floor separately.

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S(q)\thinspace u + J(q)^{\top}\lambda , \qquad J(q)\thinspace \ddot{q} + \dot{J}(q,\dot{q})\thinspace \dot{q} = 0 \qquad (10.1)
$$

$`u`$ contains the 10 joint torques and, for each foot on the floor, 2 ankle torques. Touchdown is a perfectly inelastic impact that stops the landing foot.

The fore-aft position $`p_x`$ of the CoP, measured from the ankle, follows from the ankle torque $`M_y`$, the ground forces $`F_x, F_z`$ and the height of the ankle $`h_a`$.

$$
p_x = -\frac{M_y + h_a F_x}{F_z} , \qquad -0.08 \le p_x \le 0.15 \qquad (10.2)
$$

### What a backflip needs

In flight the CoM follows a parabola and the angular momentum about it does not change. **The flight time and the angular momentum are therefore decided at the moment the feet leave the floor.** In the air the robot can only change its posture and thereby its rotation speed: pulling in the limbs reduces the moment of inertia, so the same angular momentum turns the body faster.

To gain backward angular momentum, the ground force has to pass in front of the CoM. During the thrust the CoP is at its limit near the toes (fourth panel of the figure in section 6).

---

## 4. Control

The torques are computed every 1 ms and held in between. The motion has five phases.

| Phase | Motion | Ends when |
|---|---|---|
| 1. Crouch | lowers the CoM and swings the arms back | a set time has passed |
| 2. Thrust | pushes the CoM up, leans the torso back and swings the arms forward and up | the ground force falls below 5 % of the weight |
| 3. Tuck | flexes hips and knees to turn faster | the torso has turned by 243° |
| 4. Opening | extends the legs towards the landing angle | a foot touches the floor |
| 5. Landing | absorbs the shock and returns to the initial posture | — |

### 4.1 On the floor

Desired accelerations $`b`$ are set for the CoM, the orientation of the torso and the arms. A weighted least-squares problem gives the torques that come closest to them.

$$
\min_{u}\thinspace \left\| W\thinspace (A\thinspace \ddot{q} - b) \right\|^2 + \varepsilon \left\| u \right\|^2 \qquad (10.3)
$$

It is subject to the following limits.

- The CoP stays at least 5 mm inside the edge of the sole.
- Friction stays within a coefficient of 0.7.
- Joint torques stay below their limit.
- Except in the thrust, the feet stay on the floor.

In the landing the CoM has 10 times the weight of the torso. When the sole does not allow both, the robot gives up the posture of the torso to bring the CoM back over the feet.

### 4.2 In flight

The 10 joint torques make legs and arms follow their reference angles. The rotation of the body itself cannot be controlled. In the tuck the references are angles relative to the torso. In the opening the reference of the thigh is its angle to the floor, so the legs point in the landing direction even when the rotation is a little faster or slower.

---

## 5. How the parameters were found

The 22 parameters (postures and durations of the phases, the angle at which the opening begins, and so on) were found with CMA-ES. The cost function contains the displacement at the landing, torque, work, ground force and margins to the joint limits. It is evaluated for six runs: undisturbed, pushed forwards, pushed backwards, pushed sideways with a twist, and landing on a floor 4 cm higher and 4 cm lower.

The search was stopped when the cost had almost stopped improving. The result is an example of a motion that works, not a proven optimum.

---

## 6. Detailed results

![Time series](../figures/backflip_timeseries.png)

Grey marks flight. From top: rotation of the torso, height of the CoM, ground force, CoP of the left foot, and joint torques of the left side.

- Just after takeoff, pulling the legs towards the torso briefly stops the rotation of the torso. Once the robot is tucked, the torso turns fast.
- At touchdown the torso leans 15° forward. The CoM is 14 cm in front of the ankles and returns over the feet within about 1 s.

### 6.1 Tolerated disturbances

The table lists the ranges in which the robot landed and came to rest. The controller knows neither the disturbance nor the change of the floor height.

| Disturbance | Range of success (grid) |
|---|---|
| Push along the fore-aft axis at takeoff | 9 N·s backward to 6 N·s forward (every 1 N·s) |
| Push to the side at takeoff | 7 N·s to either side (same) |
| Twist of the whole body at takeoff | 1.0 rad/s to either side (every 0.25 rad/s) |
| Height of the floor at the landing | −15 cm to +12.5 cm (every 2.5 cm) |

7 N·s changes the velocity of the whole body by 0.5 m/s. The landing position shifts accordingly and the robot stands up there; it does not walk back. With a twist the two feet land one after the other.

### 6.2 Role of the tuck and the arms

Changing a part of the motion while keeping all other parameters makes it fail.

| Change | Result |
|---|---|
| Shallower tuck | the rotation is too slow and the body hits the floor |
| Arms kept along the torso | the knees overextend during the thrust |

This shows that the motion was tuned with these movements. It does not mean that a backflip without the arms is impossible.

### 6.3 Verification

| Item | Result |
|---|---|
| CoM velocity in flight versus a parabola | at most $`8\times10^{-7}`$ m/s |
| Change of the angular momentum (3 components) in flight | at most $`4\times10^{-7}`$ kg·m²/s (total: 10.3) |
| Velocity of the ankles and yaw rate of the feet on the floor | at most $`6\times10^{-15}`$ |
| Range of the CoP, from the ankle | −7.5 to +14.5 cm (inside the sole) |
| Vertical force on the floor | always positive |
| Difference between left and right in the symmetric motion | at most $`4\times10^{-9}`$ rad |
| Energy change at the landing impact | negative (11.3 J lost) |

The control period has the following effect.

| Control period [ms] | Flight time [s] | Rise of the CoM [cm] | Displacement [cm] | Result |
|---|---|---|---|---|
| 2 | 0.532 | 18.9 | +0.9 | success |
| 1 (default) | 0.531 | 18.3 | −1.1 | success |
| 0.5 | 0.531 | 18.0 | −1.9 | success |
| 0.25 | 0.530 | 17.9 | −2.3 | success |

---

## 7. Code map

| Item | File | Function / type |
|---|---|---|
| Robot parameters and state | `parameter.hpp` | `Coord`, `FlipParam` |
| Values of the motion parameters | `motion.hpp` | `backflip()` |
| Kinematics, inertia matrix, contact constraints | `body.hpp` | `Kin`, `massMatrix()`, `contact()` |
| Equations of motion (10.1) | `control.hpp` | `Dynamics` |
| Control on the floor (10.2)(10.3) | `control.hpp` | `Control::stance()` |
| Control in flight | `control.hpp` | `Control::flight()` |
| Landing impact | `simulation.hpp` | `impact()` |
| Phase switching, takeoff and touchdown, failure checks | `simulation.hpp` | `simulate()` |

### Output files

| File | Content |
|---|---|
| `result.csv` | Time and state (32 columns, in the order of `Coord` in `parameter.hpp`) |
| `input.csv` | Joint torques and ankle torques |
| `lambda.csv` | Ground force, moment about the vertical axis and CoP of each foot |
| `phase.csv` | Phase, feet on the floor, energy, CoM position and velocity, angular momentum |
| `links.csv` | 3D positions of the joints and hands |
| `summary.csv` | Flight time, rotation speed, largest torque and so on (one row) |

---

## 8. Running the program

```bash
cd 10_Backflip_3D
cmake -S . -B build
cmake --build build --config Release
./build/biped_backflip                # backflip on the spot
./build/biped_backflip --push-y 4     # pushed to the left at takeoff
./build/biped_backflip --floor -0.1   # landing on a floor 10 cm lower
python3 analyze.py                    # plots and 3D animation
```

When the robot fails, the exit code is 1 and the CSV files hold the motion up to that moment.

---

## 9. Limitations and possible extensions

- **A sole on the floor is assumed not to move, and neither heel nor toe can lift.** A real takeoff rolls onto the toes first.
- The angle of the ankles in flight is not part of the model. The feet in the figures and the animation are drawn for clarity, and the soles are assumed to land parallel to the floor.
- The landing impact is instantaneous, so the landing force of 3.2 times the weight does not include the force of that instant.
- Joint power and speed are not limited. A 14 kg robot that needs up to 1490 W would require strong actuators in practice.
- The required friction coefficient is 0.63. The motion does not work on a slippery floor.
- Apart from the angle between thigh and torso, collisions between limbs and torso are not checked.
- The robot does not take a step to recover after the landing.
