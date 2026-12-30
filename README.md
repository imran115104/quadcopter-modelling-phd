# Quadcopter Mathematical Modelling & Digital Twin (`quadcopter-modelling-phd`)

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MATLAB](https://img.shields.io/badge/MATLAB-Digital%20Twin-orange.svg)](https://www.mathworks.com/products/matlab.html)

A structured, research-grade MATLAB implementation of first-principles quadcopter mathematical modelling—progressing from Newton's second law and state-space physics through rotor propulsion, energy endurance, nonlinear/linear stability, stochastic uncertainty, multi-fidelity analysis, and a complete closed-loop digital twin.

---

## Book Credit & Inspiration

This repository is inspired by and builds upon the first-principles pedagogy of **Dr. Ma Mohin**'s textbook:

> **Dr. Ma Mohin**, [*Mathematical Modelling of Drones for Beginners: From Newton's Second Law to a Quadcopter Model for Vertical Flight in MATLAB*](https://www.amazon.co.uk/dp/B0HY8XG1SH) (Book 3 in the *MATLAB Drone Coding for Beginners* series, 2026).

All foundational physical assumptions, incremental modelling stages, and verification concepts pay tribute to Dr. Ma Mohin's work, extended here into a modular MATLAB package (`+drone`), automated unit-test suite, publication-ready LaTeX poster materials, and technical dissemination notes.

```bibtex
@book{mohin2026mathematical,
  author    = {Mohin, Ma},
  title     = {Mathematical Modelling of Drones for Beginners: From Newton's Second Law to a Quadcopter Model for Vertical Flight in MATLAB},
  year      = {2026},
  edition   = {1st},
  url       = {https://www.amazon.co.uk/dp/B0HY8XG1SH}
}
```

---

## Repository Architecture

```text
quadcopter-modelling-phd/
├── +drone/                                 # Reusable MATLAB package (parameters, models, solvers, utilities)
├── modules/
│   ├── m01_state_space_physics/            # Part I (Ch. 1–2): Vertical flight physics & state-space building blocks
│   │   └── figures/
│   ├── m02_propulsion_and_energy/          # Part II (Ch. 3–4): Rotor thrust identification, power & flight time
│   │   └── figures/
│   ├── m03_dynamics_and_linearization/     # Part II–III (Ch. 5–6): Time-domain integration, linearization & stability
│   │   └── figures/
│   ├── m04_stochastic_and_fidelity/        # Part III (Ch. 7–8): Stochastic gusts, Monte Carlo & multi-fidelity models
│   │   └── figures/
│   └── m05_closed_loop_digital_twin/       # Part IV (Ch. 9+): Complete integrated model & closed-loop digital twin
│       └── figures/
├── tests/                                  # MATLAB unit & verification tests (runtests)
├── poster/                                 # LaTeX academic poster sources and publication figures
├── linkedin/                               # Technical write-ups, visual summaries, and outreach assets
├── .gitignore                              # MATLAB, Simulink, and LaTeX ignore rules
├── LICENSE                                 # MIT License
└── README.md
```

---

## Module Roadmap

| Module | Focus Area | Book Alignment | Key Deliverables |
| :--- | :--- | :--- | :--- |
| `m01_state_space_physics` | Vertical dynamics, force balance, state-space formulation | Part I (Ch. 1–2) | Point-mass equations, states/inputs/outputs/disturbances, analytical checks |
| `m02_propulsion_and_energy` | Rotor aerodynamics, thrust-stand fitting, battery endurance | Part II (Ch. 3–4) | Quadratic thrust model ($T = k_T \omega^2$), power budget, flight-time curves |
| `m03_dynamics_and_linearization` | Numerical integration, nonlinear vs. linearized dynamics | Ch. 5–6 | Explicit Euler vs. RK4/`ode45`, hover equilibrium, Jacobian & pole stability |
| `m04_stochastic_and_fidelity` | Parameter uncertainty, wind gusts, model-fidelity trade-offs | Ch. 7–8 | Monte Carlo ensembles, stochastic gust disturbances, drag & motor-lag fidelity |
| `m05_closed_loop_digital_twin` | Integrated quadcopter model & closed-loop altitude control | Part IV (Ch. 9+) | Full digital twin, controller synthesis, actuator saturation & validation |

---

## Getting Started

1. **Clone the repository:**
   ```bash
   git clone https://github.com/imran115104hub/quadcopter-modelling-phd.git
   cd quadcopter-modelling-phd
   ```
2. **Open in MATLAB:**
   Set the MATLAB Current Folder to `quadcopter-modelling-phd` so the `+drone` package namespace is immediately available on the path.
3. **Run the verification test suite (once tests are added):**
   ```matlab
   results = runtests('tests', 'IncludeSubfolders', true);
   table(results)
   ```

---

## Author & Connect

**Muhammad Imran Quraish**

- GitHub: [https://github.com/imran115104hub](https://github.com/imran115104hub)
- LinkedIn: [https://www.linkedin.com/in/muhammad-imran-quraish/](https://www.linkedin.com/in/muhammad-imran-quraish/)

---

## License & Disclaimer

This project is licensed under the [MIT License](LICENSE). All models and illustrative parameters are developed for educational and research purposes and must not be used directly for the design or certification of real aircraft. MATLAB® and Simulink® are registered trademarks of The MathWorks, Inc.
