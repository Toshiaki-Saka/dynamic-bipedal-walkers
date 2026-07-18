# Bibliography

A list of the original papers and related materials referenced in this repository. If you use the code in this repository for your research, please cite the original paper of the corresponding model.

---

## Original papers (the theoretical foundation of this repository)

### [1] Fumihiko Asano (2013)

> **Fumihiko Asano**, "Stability principle underlying passive and active dynamic gaits of the rimless wheel and its application to finite-time gait generation" (in Japanese), *Journal of the Robotics Society of Japan*, **31**(4), 435-445, 2013.
>
> DOI: <https://doi.org/10.7210/jrsj.31.435>
> JAIST Repository: <https://hdl.handle.net/10119/11545>
> PDF: [`papers/023_asano.pdf`](papers/023_asano.pdf)

**Corresponding model**: Model 1 (rimless wheel) / [`docs/en/01_rimless.md`](01_rimless.md)

**Summary**: The asymptotic stability principle underlying the passive walking of an 8-spoke rimless wheel is formulated as a transition function of the state error. Furthermore, for an active rimless wheel with added ankle torque, the paper derives the conditions for finite-time (deadbeat) gait generation in a linearized model. An extension to an underactuated rimless wheel with a torso link is also discussed.

---

### [2] Toshiaki Saka (2015)

> **Toshiaki Saka**, "Three-degree-of-freedom passive walking of a compass-like biped robot considering slipping contact at the support-leg contact point" (in Japanese), Master's thesis, JAIST, 2015.
>
> JAIST Repository: <https://hdl.handle.net/10119/12924>
> PDF: [`papers/026,7_saka.pdf`](papers/026,7_saka.pdf)

**Corresponding models**:
- Model 2 (point-foot compass biped) / [`docs/en/02_passive_pointfoot.md`](02_passive_pointfoot.md) (Chapter 2)
- Model 3 (semicircular foot, with slipping) / [`docs/en/03_passive_semicircular.md`](03_passive_semicircular.md) (Chapters 3-4)

**Summary**: Removing the assumption implicitly made by conventional passive walking models that "the support leg's contact point does not slip," this work proposes a three-degree-of-freedom passive walking model that accounts for slipping contact. Coulomb friction is incorporated into the model, and the improvement in walking performance obtained by adding a semicircular foot is demonstrated through numerical analysis.

---

### [3] Masataka Oshima (2013)

> **Masataka Oshima**, "Dynamic-walking analysis of an underactuated biped robot generating a double-support phase, and a study on falling" (in Japanese), Master's thesis, JAIST, 2013.
>
> JAIST Repository: <https://hdl.handle.net/10119/11305>
> PDF: [`papers/025_ohshima.pdf`](papers/025_ohshima.pdf)

**Corresponding model**: Model 5 (underactuated biped with a knee joint) / [`docs/en/05_underactuated_knee.md`](05_underactuated_knee.md)

**Summary**: This work analyzes the dynamic walking of an underactuated biped robot with a knee joint in each leg. It shows that the double-support phase, conventionally treated as instantaneous, has a finite duration, and it establishes a method for determining state transitions from the sign of an undetermined multiplier at impact. A control system design is proposed that switches among three phases: free joint, constant torque, and output PD control.

---

### [4] Yukihiro Akutsu (2014)

> **Yukihiro Akutsu**, "Fast and robust gait generation of a biped robot with a dynamic vibration absorber in its legs" (in Japanese), Master's thesis, JAIST, 2014.
>
> JAIST Repository: <https://hdl.handle.net/10119/12016>
> PDF: [`papers/024_akutsu.pdf`](papers/024_akutsu.pdf)

**Corresponding model**: Model 4 (underactuated biped with a dynamic vibration absorber) / [`docs/en/04_underactuated_dva.md`](04_underactuated_dva.md)

**Summary**: This work proposes an underactuated biped robot with a dynamic vibration absorber (DVA) built into its legs. Aiming to combine the speed performance of rigid legs with the rough-terrain adaptability of viscoelastic legs, it suppresses bifurcation phenomena through input-output linearization control and analyzes adaptation to stepping over bumps and walking on continuously rough terrain.

---

## How to cite

If you use the code in this repository for your research, we would appreciate it if you would cite this repository **in addition to the relevant original paper(s)**. Citation information in BibTeX and CFF formats is provided in [`CITATION.cff`](../../CITATION.cff) at the repository root.

On the GitHub repository page, you can also obtain citation information from the "Cite this repository" button at the top right.

---

## Related technical background

The main technical components used in this repository's implementation are as follows.

- **Eigen** — a linear algebra library for C++. <https://eigen.tuxfamily.org/>
- **Dormand-Prince method (DOPRI5, RK45)** — an adaptive-step Runge-Kutta method. The same scheme as MATLAB's `ode45`.
  Dormand, J. R., & Prince, P. J. (1980). "A family of embedded Runge-Kutta formulae". *Journal of Computational and Applied Mathematics*, **6**(1), 19-26.

These are not the theoretical foundation of this repository but are used as tools for the implementation.
