# Model 7 — Underactuated Biped with a Torso and Arm Swing

## About this document

This document explains the theory and implementation of `7_Underactuated_Knee_ArmSwing/`. A torso and two arms are added to the legs of model 5 to measure **what arm swing contributes to walking, and how much**.

**This model does not reproduce a particular paper; it is an extension made in this repository.** The legs, the impact model and the three control phases follow reference [3] (Oshima). The way of looking at the effect of arm swing follows the study of Collins et al. [6].

We recommend reading [`05_underactuated_knee.md`](05_underactuated_knee.md) first.

---

## 1. Summary of the findings

Steady walking at about 1.42 m/s (40th step). The leg gait parameters are the same; only the arm amplitude differs.

| Quantity | Arms fixed | Opposite to the leg (human) | Together with the leg |
|---|---|---|---|
| Amplitude [rad] | 0 | +0.30 | −0.30 |
| Vertical-axis moment needed at the stance foot, peak [N·m] | 1.37 | **0.94 (−31 %)** | 1.99 (+46 %) |
| Same, RMS [N·m] | 0.78 | **0.45 (−42 %)** | 1.18 (+52 %) |
| Friction coefficient needed against twisting | 0.44 | **0.31 (−30 %)** | 0.65 (+46 %) |
| Twisting slip on a floor with friction 0.25 [deg/step] | 0.55 | **0.00** | 1.89 |
| Walking speed [m/s] | 1.419 | 1.418 | 1.418 |
| Cost of transport (CoT) | 0.1353 | 0.1376 (+1.7 %) | 0.1376 (+1.7 %) |

- **The contribution is the cancellation of body twist.** The twisting moment the stance foot needs from the floor drops by about 30 %, and the body keeps its heading on a slippery floor.
- **Speed does not increase, and joint work increases slightly**, because moving the arms costs work.
- Swinging the arms together with the legs makes the twist worse.

---

## 2. Dynamics

### 2.1 Robot

The legs are identical to model 5. The 10 kg hip mass of model 5 is divided into hip 2 kg, torso 6.6 kg and arms 0.7 kg × 2. The total stays 14 kg.

$$
q = \begin{bmatrix} x & y & \theta_1 & \theta_2 & \theta_3 & \theta_4 & \phi & \alpha_s & \alpha_w \end{bmatrix}^{\top}
$$

$`\phi`$ is the torso angle; $`\alpha_s, \alpha_w`$ are the absolute angles of the arms on the stance side and the swing side. There are six joint torques (stance knee, stance hip, swing hip, swing knee, two shoulders). Single support has 7 degrees of freedom, so the degree of underactuation is 1, as in model 5.

### 2.2 Equations of motion

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^{\top}\lambda , \qquad J(q)\thinspace \ddot{q} + \dot{J}(q,\dot{q})\thinspace \dot{q} = 0 \qquad (7.1)
$$

The position of each mass is a sum of lengths $`c_{ik}`$ along the links, starting from the tip of the stance leg. Therefore

$$
s_k = \sum_i m_i c_{ik}, \qquad W_{jk} = \sum_i m_i c_{ij} c_{ik}, \qquad M_{jk} = W_{jk}\cos(\theta_j-\theta_k) \qquad (7.2)
$$

(with the moments of inertia of torso and arms added on the diagonal). With massless torso and arms this reduces to model 5.

### 2.3 Moment about the vertical axis

The motion itself is planar (sagittal). Legs and arms are offset sideways from the midline, so their fore-aft accelerations produce a moment about the vertical axis. For the body to keep its heading, the stance foot must receive from the floor

$$
M_z = \sum_i m_i\thinspace (z_i - z_{\mathrm{foot}})\thinspace \ddot{x}_i \qquad (7.3)
$$

where $`z`$ is the lateral position: 0.18 m for the arms, 0.08 m for the hip joints and 0.05 m for the feet. The legs lean inwards from hip to foot.

When the swinging leg tends to twist the body one way, an arm moving in the opposite direction adds a term of opposite sign. This is the cancellation mechanism.

### 2.4 Twisting slip

The foot is an arc, so it touches the floor along a line of width $`w_{\mathrm{foot}} = 0.10`$ m. With uniform pressure it can resist

$$
|M_z| \le \mu\thinspace N\thinspace \frac{w_{\mathrm{foot}}}{4} \qquad (7.4)
$$

Beyond this limit, the whole body is approximated as one rigid body turning about the stance foot, and the slip angle is integrated with Coulomb friction. **The slip angle is not fed back to the sagittal motion.** Double support and the instant of impact are assumed to be slip-free.

---

## 3. Control law

The legs follow the three control phases of model 5 (double support with free joints, double support with constant torque, single support with trajectory tracking). Torso and arms track their references in all phases by input-output linearization and PD control.

Each reference is a 5th-order polynomial that reaches its target a time $`T_{\mathrm{arm}}`$ after touchdown. For an amplitude $`A`$, the arm on the side of the new stance leg swings forward to $`+A`$ and the other arm backward to $`-A`$. The legs do the reverse, so $`A > 0`$ is the human pattern, opposite to the leg of the same side.

### The sign does not matter in the sagittal plane

The two arms have equal mass and length and swing in antiphase, so changing the sign of $`A`$ is the same as exchanging the arms. The planar motion cannot tell the two apart: speed and CoT are identical (see the table in section 1). **The direction of the arm swing matters only about the vertical axis.**

---

## 4. How the gait parameters were found

Two gaits were searched with an evolution strategy (CMA-ES) at a target speed of 1.4 m/s.

- The cost function is the CoT plus penalties for tripping, required friction and so on.
- Both searches have the same penalty for exceeding a friction coefficient of 0.33 against twisting.
- The starting point and the number of evaluations are the same. Two random seeds were run for each, and the better result was kept.

| Search | Amplitude chosen [rad] | Friction needed against twisting | CoT |
|---|---|---|---|
| Amplitude free (`gaitSwing()`) | 0.196 | 0.31 (within the limit) | 0.137 |
| Arms fixed (`gaitFixed()`) | 0 | 0.37 (over the limit) | 0.130 |

With the twisting condition, the search chose to swing the arms by itself. Without it, this model has no reason to do so, because the CoT only increases. The search with fixed arms found no gait within the limit, but given the limited search effort this does not prove that none exists.

The default amplitude of `gaitSwing()` is set to 0.30 rad, where the twist is smaller still.

---

## 5. Results

![Snapshots](../figures/arm_strobe.png)

One colour is one side of the body. Arms and legs swing in opposite directions.

![Effect of the amplitude](../figures/arm_sweep.png)

The amplitude is varied from −1 to 1 rad (40 steps each, friction coefficient 0.25). For both gaits the twist is smallest at a positive amplitude of around 0.4 rad, and **it grows again when the arms swing too far**. CoT and speed are symmetric.

![Time series](../figures/arm_timeseries.png)

From top: arm and thigh angles, leg torques, shoulder torques, vertical-axis moment with the friction limit, and twisting slip. In the first two steps from rest the arms swing fast against legs that are still slow, and the foot slips more, not less (about 4.7° in step 1). The effect in section 1 is that of steady walking.

### 5.1 Comparison with human experiments

Collins et al. [6] measured the peak vertical ground reaction moment in human walking.

| Condition | Human experiment [6] [N·m] | Relative to fixed arms | This model, relative |
|---|---|---|---|
| Normal arm swing | 3.0 | 0.63 | 0.69 |
| Arms held by the subject | 4.8 | 1 | 1 |
| Reversed arm swing | 8.8 | 1.83 | 1.46 |

The order, and the reduction by about 30 % with normal arm swing, agree. Mass and dimensions of the robot differ from a human, so absolute values cannot be compared.

The energy trend does not agree. In humans, holding the arms raises the metabolic cost by 12 %, whereas in this model swinging them raises the CoT by 1.7 %. A likely reason is that the CoT here counts only mechanical joint work and has no cost corresponding to the muscle activity that resists the twisting moment.

### 5.2 Verification

| Item | Result |
|---|---|
| Difference from $`M, h, J`$ of model 5 with massless torso and arms | at most $`3\times10^{-14}`$ |
| Joint power versus rate of change of energy (unconstrained, 200 random states) | relative difference at most $`2\times10^{-6}`$ |
| Velocity error of the rolling constraint | at most $`4\times10^{-11}`$ m/s |
| Change of the CoT when the largest step goes from 2 ms to 0.5 ms | 0.04 % |
| Convergence (change of speed per step at the 40th step) | $`2\times10^{-5}`$ m/s |
| The 82 conditions of the amplitude sweep, 40 steps each | all completed |

---

## 6. Code map

| Item | File | Function / type |
|---|---|---|
| Robot parameters and state | `parameter.hpp` | `GaitParam`, `makeS()` |
| Gait parameter values | `gait_table.hpp` | `gaitSwing()`, `gaitFixed()` |
| $`M, h`$ (7.2), CoM, energy | `body.hpp` | `get_M()`, `get_h()` |
| Vertical-axis moment (7.3) | `body.hpp` | `yawMoment()`, `yawInertia()` |
| Kinematics, references | `gait.hpp` | `pose()`, `quintic()`, `bump()` |
| Equations of motion (7.1), control law | `dynamics.hpp` | `evaluate()` |
| Impact and exchange of sides | `change.hpp` | `impact()` |
| Phase switching, twisting slip (7.4), failure checks | `simulation.hpp` | `simulate()` |

### Output files

| File | Content |
|---|---|
| `result.csv` | Time and state (18 columns) |
| `input.csv` | Joint torques (`u5,u6` are the shoulders) |
| `lambda.csv` | Ground reaction forces |
| `phase.csv` | Step number, control phase, clearance, energy, CoM height, $`M_z`$, slip angle |
| `steps.csv` | Period, speed, CoT, $`M_z`$, required friction and so on for each step |
| `arm_sweep.csv` | Amplitude sweep (with `--sweep`) |

---

## 7. Running

```bash
cd 7_Underactuated_Knee_ArmSwing
cmake -S . -B build
cmake --build build --config Release
./build/arm_swing_walker                                # arm swing (amplitude 0.30 rad)
./build/arm_swing_walker --arm 0 --steps 40 --mu 0.25   # arms fixed, slippery floor
./build/arm_swing_walker --arm -0.3 --steps 40 --mu 0.25 # together with the legs
./build/arm_swing_walker --sweep                        # amplitude sweep
python3 analyze.py                                      # plots and animation
```

---

## 8. Limitations and possible extensions

- The motion is planar. The twist is computed from the planar motion; torsion of the body, rotation of pelvis and chest, and lateral sway are not modelled.
- Twisting slip is assumed not to affect the gait. Fore-aft friction and twisting friction share the same friction force, which is not taken into account, so slip is underestimated.
- The lateral dimensions (such as 0.18 m for the arms) are assumed values, and the size of $`M_z`$ depends on them.
- The required friction coefficient depends on the assumption that the foot touches the floor along a 0.10 m line.
- Each arm is one link without an elbow, and joint torques are not limited.

---

## 9. References

- [3] Masataka Oshima (2013): "Dynamic-walking analysis of an underactuated biped robot generating a double-support phase, and a study on falling" (in Japanese), Master's thesis, JAIST. <https://hdl.handle.net/10119/11305>
- [6] S. H. Collins, P. G. Adamczyk, A. D. Kuo (2009): "Dynamic arm swinging in human walking", *Proceedings of the Royal Society B*, **276**(1673), 3679–3688. <https://doi.org/10.1098/rspb.2009.0664>
