# Overview — research lineage and included models

This repository implements, in C++, the bipedal-walking-robot dynamics models studied in
the Asano Laboratory at JAIST. This document gives an overview of how the five included
models fit into the research lineage, and what each one is for.

The equations and implementation details of each model are documented (in Japanese) in
[`01_rimless.md`](../ja/01_rimless.md) through [`05_underactuated_knee.md`](../ja/05_underactuated_knee.md).

> This is an English overview. The full documentation set (fundamentals, per-model
> theory, extending guide) is currently written in Japanese under [`docs/ja/`](../ja/).

---

## Research lineage

![Research lineage](../figures/research_lineage.png)

Research on walking robots usually starts not from complex models but from understanding
the principles of stability in the *simplest* walking systems. The five models here are
arranged so that complexity grows step by step, from that minimal model up to realistic
underactuated control.

### Tier 1: theoretical foundation — the rimless wheel

The simplest walking model is the **rimless wheel**: a wheel with its rim removed,
leaving only spokes, whose motion rolling down a slope corresponds to "walking." Having
no actuators, it is the minimal model of **passive dynamic walking**, driven by gravitational
potential alone.

Asano (2013) formulated, for this model, the fact that passive walking is always
asymptotically stable, expressed cleanly as a state-error transition function. He also
derived the conditions for finite-time gait generation when the model is actuated (an
ankle torque is added). This became the theoretical foundation for the later work.

→ Implemented here as **model 1** ([`1_Rimless`](../../1_Rimless/)).

### Tier 2: passive-walking model — a compass biped with slipping contact

Extending the rimless wheel, a **compass-like biped** connects two legs at a hip joint.
Saka (2015) removed the assumption — implicit in earlier passive-walking models — that
"the support-leg contact point does not slip," and proposed a **three-degree-of-freedom
passive-walking model that accounts for slipping contact.**

This model enables walking analysis on low-friction ground (ice, sand, frozen roads) and
clarifies the constraints required for natural, stable walking. It also shows the gait
improvement obtained by adding semicircular feet.

→ Implemented here as **model 2** (point-foot version, [`2_PassiveWalking_Non_Semicircular`](../../2_PassiveWalking_Non_Semicircular/))
and **model 3** (semicircular-foot / with-slip version, [`3_PassiveWalking_Semicircular`](../../3_PassiveWalking_Semicircular/)).

### Tier 3: underactuated control — bipeds with a knee joint or a dynamic vibration absorber

Because passive walking relies on gravitational potential alone, it cannot walk on flat
ground or uphill. This motivates **underactuated control**, which generates a gait with
fewer actuators than the system's degrees of freedom. Two underactuated models are
included.

**Masataka Oshima (2013)** studied an underactuated biped with a knee joint on each leg,
analysing dynamic walking in which the **double-support phase** — usually treated as
instantaneous — has finite duration. The control system switches among three phases:
free joint, constant torque, and output PD control.

**Yukihiro Akutsu (2014)** proposed an underactuated biped with a **dynamic vibration
absorber (DVA)** in its legs. The leg frame combines the speed of a rigid leg with the
rough-terrain adaptability of a visco-elastic leg; control via input–output linearization
suppresses bifurcation and achieves fast, robust gait generation and step climbing.

→ Implemented here as **model 4** ([`4_Underactuated_DVA`](../../4_Underactuated_DVA/))
and **model 5** ([`5_Underactuated_Knee`](../../5_Underactuated_Knee/)).

---

## The included models

| # | Model | DoF | Actuation | Paper |
|---|---|---|---|---|
| 1 | Rimless wheel | 1 (stance phase) | Passive | Asano (2013) |
| 2 | Point-foot compass biped | 2 | Passive | Saka (2015), Ch. 2 |
| 3 | Semicircular-foot compass biped (with slip) | 3 | Passive | Saka (2015), Ch. 3–4 |
| 4 | Biped with a dynamic vibration absorber | 6 | Underactuated | Akutsu (2014) |
| 5 | Biped with a knee joint | 5 | Underactuated | Oshima (2013) |

"DoF" is the dimension of the generalized coordinates in the stance phase. Complexity
grows along the lineage order (1 → 5).

---

## Terminology

- **Passive dynamic walking** — walking driven by gravitational potential alone, with no
  actuators; assumes a downhill slope.
- **Underactuated control** — generating a gait with fewer actuators than the system's
  degrees of freedom (models 4 and 5 here).
- **Fully actuated** — every joint is controlled, as in a typical industrial robot; not
  included in this repository.
- **Dynamic walking** — the umbrella term for walking that exploits inertia, whether
  passive or actuated; includes limit-cycle walking.

---

## Common theoretical framework

All five models are formulated in the same common framework.

1. Choose **generalized coordinates** `q` and write each link's **center-of-mass
   coordinates** in terms of `q`.
2. Compute the Lagrangian `L = T − U` and substitute it into the **Lagrange equations**.
3. Rearranged, the equations of motion take the standard form
   `M(q) q̈ + h(q, q̇) = J(q)ᵀ λ` (with a drive term `S·u` on the right for the
   underactuated models, and spring/damper terms `K(q, q̇)` on the left for the DVA model).
4. Solving jointly with the velocity constraints, **eliminate the multiplier λ** and
   rearrange into a numerically integrable form solved for the acceleration `q̈`.
5. **Numerically integrate** (Dormand–Prince RK45, adaptive step) to obtain `q(t)`.
6. Detect swing-foot touchdown by **collision detection** (a zero-crossing test), update
   the velocity with the **impact equation**, and swap the support and swing legs.
7. Repeating the stance phase and the impact traces out a **limit-cycle gait**.

Each model's document (starting from [`01_rimless.md`](../ja/01_rimless.md)) follows this
framework, showing the derivation and its correspondence with the implementation files.

---

## What to read next

- Multibody-dynamics fundamentals: [`fundamentals.md`](../ja/fundamentals.md) — Lagrange
  equations, impact theory, etc.; recommended as prerequisite reading (Japanese).
- Theory and implementation of each model: [`01_rimless.md`](../ja/01_rimless.md) –
  [`05_underactuated_knee.md`](../ja/05_underactuated_knee.md) (Japanese).
- Build and run details: [`build_and_run.md`](../ja/build_and_run.md) (Japanese).
- Extending this code for research: [`extending.md`](../ja/extending.md) (Japanese).
- Bibliography: [`references.md`](../ja/references.md).
