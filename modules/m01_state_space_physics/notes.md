# Module 01: Vertical State-Space Physics — Verification & Results Notes

**Environment:** MATLAB `26.1.0.3312084 (R2026a) Update 4` (Symbolic Math Toolbox, Control System Toolbox, Aerospace Toolbox, MATLAB Test)  
**Shared Package:** `+drone/params.m`, `+drone/vertical_rhs.m`  
**Scripts & Tests:** `verify_symbolic_m01.m`, `run_module01.m`, `tests/TestModule01Physics.m`

---

## 1. Symbolic Verification (`verify_symbolic_m01.m`)

```text
=========================================================================
MODULE 01: SYMBOLIC VERIFICATION (Symbolic Math + Aerospace Toolboxes)
=========================================================================

1) Body-to-Inertial Rotation Matrix R_BI = Rz(psi)*Ry(theta)*Rx(phi):
[cos(psi)*cos(theta), cos(psi)*sin(phi)*sin(theta) - cos(phi)*sin(psi), sin(phi)*sin(psi) + cos(phi)*cos(psi)*sin(theta)]
[cos(theta)*sin(psi), cos(phi)*cos(psi) + sin(phi)*sin(psi)*sin(theta), cos(phi)*sin(psi)*sin(theta) - cos(psi)*sin(phi)]
[        -sin(theta),                              cos(theta)*sin(phi),                              cos(phi)*cos(theta)]
 
   Inertial Thrust Vector R_BI * [0; 0; T]:
T*(sin(phi)*sin(psi) + cos(phi)*cos(psi)*sin(theta))
T*cos(phi)*sin(psi)*sin(theta) - T*cos(psi)*sin(phi)
                               T*cos(phi)*cos(theta)
 
   Inertial z-Thrust Component Tz = T*cos(phi)*cos(theta)  [EXACT MATCH]

2) Numerical Cross-Check vs. Aerospace Toolbox angle2dcm(psi,theta,phi,'ZYX')':
   Trial   psi [rad]   theta [rad]  phi [rad]   Max |Delta R| 
   ----------------------------------------------------------
   1        -0.788288   -0.982477   -3.012256       1.110e-16
   2        +2.831922   -1.262110   +2.952531       0.000e+00
   3        +1.457661   +1.045797   +2.088799       0.000e+00
   4        +0.619890   +0.288784   -1.807427       0.000e+00
   5        -2.161299   +0.594254   -1.999153       1.110e-16
   Overall Max Matrix Error = 1.110e-16 (< 1e-12)  [PASS]

3) Symbolic Vertical Dynamics & State-Space Analysis:
   a_z(T, d_z, m_dot, v_rel_z) = (d_z - g*m + m_dot*v_rel_z + T*cos(phi)*cos(theta))/m
   Transfer Function G(s)      = (cos(phi)*cos(theta))/(m*s^2)  [EXACT MATCH]

   Controllability Matrix C_mat = ctrb(A, B):
[                      0, (cos(phi)*cos(theta))/m]
[(cos(phi)*cos(theta))/m,                       0]
 
   det(ctrb(A, B))             = -(cos(phi)^2*cos(theta)^2)/m^2

   Observability Matrix O_mat = obsv(A, C):
[1, 0]
[0, 1]
 
   Exact rank(subs(C_mat, theta, pi/2)) = 0  [COLLAPSED TO 0]
   Exact rank(subs(O_mat, theta, pi/2)) = 2  [FULLY OBSERVABLE]

All symbolic verifications passed.
```

---

## 2. Hand Calculation vs. MATLAB Verification Table (`run_module01.m`)

```text
============================================================================================
MODULE 01: HAND CALCULATION VS. MATLAB VERIFICATION TABLE
============================================================================================
Quantity                                            Hand Math        MATLAB       |Error|
--------------------------------------------------------------------------------------------
Worked Ex. 1.1: Weight W [N]                         7.357500      7.357500     0.000e+00
Worked Ex. 1.1: Net Force F_net [N]                  0.642500      0.642500     7.772e-16
Worked Ex. 1.1: Vertical Accel z_ddot [m/s^2]        0.856667      0.856667     3.333e-08
Worked Ex. 2.1: Velocity z_dot [m/s]                 0.800000      0.800000     0.000e+00
Worked Ex. 2.1: Accel z_ddot [m/s^2]                 0.390000      0.390000     1.887e-15
Worked Ex. 2.1: Output y = z [m]                     2.400000      2.400000     0.000e+00
Listing 2.2: z_A(3 s) [m]                           16.000000     16.000000     7.105e-15
Listing 2.2: z_B(3 s) [m]                            4.000000      4.000000     7.994e-15
Listing 2.2: Separation |z_A - z_B| [m]             12.000000     12.000000     0.000e+00
Strong Downdraft: a_z (d_z = -0.45 N) [m/s^2]       -0.010000     -0.010000     1.896e-15
Datasheet Standard: T_max [N]                       14.715000     14.715000     0.000e+00
Datasheet Standard: TWR [-]                          2.000000      2.000000     0.000e+00
Datasheet Standard: theta_max [deg]                 60.000000     60.000000     7.105e-15
Datasheet Thermal: TWR [-]                           1.666667      1.666667     3.333e-08
Datasheet Thermal: theta_max [deg]                  53.130102     53.130102     4.584e-08
Hover Multiplier (phi=0, theta=20 deg) [-]           1.064178      1.064178     2.752e-08
Hover Multiplier (phi=0, theta=30 deg) [-]           1.154700      1.154701     3.838e-08
Hover Multiplier (phi=0, theta=45 deg) [-]           1.414214      1.414214     3.763e-08
Meshchersky Reaction: delta a_z [m/s^2]              0.066667      0.066667     0.000e+00
Rank C_mat (theta = 0 deg, tol=1e-12)                2.000000      2.000000     0.000e+00
Rank C_mat (theta = 45 deg, tol=1e-12)               2.000000      2.000000     0.000e+00
Rank C_mat (theta = 90 deg, tol=1e-12)               0.000000      0.000000     0.000e+00
Rank O_mat (theta = 90 deg, tol=1e-12)               2.000000      2.000000     0.000e+00
============================================================================================
```

---

## 3. Formal Unit Test Suite (`results = runtests('tests/TestModule01Physics.m')`)

**Summary:** `8 Passed, 0 Failed, 0 Incomplete`

| Test Case | Passed | Failed | Incomplete | Duration (s) |
| :--- | :---: | :---: | :---: | :---: |
| `TestModule01Physics/testWorkedExample1_1` | `true` | `false` | `false` | `0.12330` |
| `TestModule01Physics/testWorkedExample2_1` | `true` | `false` | `false` | `0.01693` |
| `TestModule01Physics/testListing2_2HoverDivergence` | `true` | `false` | `false` | `0.00733` |
| `TestModule01Physics/testStrongDowndraftReversal` | `true` | `false` | `false` | `0.00166` |
| `TestModule01Physics/testDatasheetTwrAndTiltCeiling` | `true` | `false` | `false` | `0.00560` |
| `TestModule01Physics/testMeshcherskySignCheck` | `true` | `false` | `false` | `0.00320` |
| `TestModule01Physics/testControllabilityObservabilityRanks` | `true` | `false` | `false` | `0.00785` |
| `TestModule01Physics/testSymbolicVsAngle2DcmRotation` | `true` | `false` | `false` | `0.18167` |

---

## 4. Generated Publication Figures (`modules/m01_state_space_physics/figures/`)

All 3 figures were exported in both **600 DPI PNG** and **vector PDF** (`ContentType="vector"`) using `tiledlayout(1, 2)`, LaTeX interpreters, and the colorblind-safe Okabe-Ito palette:

1. `fig01_tilt_payload_envelope.{png,pdf}` — (a) $\ddot{z}_{\max}(m, \theta)$ contour envelope at $T_{\max} = 14.715\;\mathrm{N}$ with zero-margin boundary and Standard $(0.75\;\mathrm{kg}, 60.0^\circ)$ / Thermal $(0.90\;\mathrm{kg}, 53.1^\circ)$ ceilings; (b) hover thrust multiplier $1/(\cos\phi\cos\theta)$ for $\phi \in \{0^\circ, 15^\circ, 30^\circ\}$ annotating $+6.4\%\;(20^\circ)$, $+15.5\%\;(30^\circ)$, and $+41.4\%\;(45^\circ)$.
2. `fig02_phase_portrait.{png,pdf}` — (a) Forced vertical phase plane over $z \in [0, 20]\;\mathrm{m}$, $v_z \in [-3, 3]\;\mathrm{m/s}$ with quiver vector field and exact analytical parabolas for Worked Ex. 1.1, Worked Ex. 2.1, and strong downdraft apex reversal; (b) Open-loop hover manifold ($T = mg, v_z = 0$) showing Listing 2.2 divergence of $x_A(0) = [10; 2]^\top$ and $x_B(0) = [10; -2]^\top$ to $12.0\;\mathrm{m}$ separation at $t = 3\;\mathrm{s}$.
3. `fig03_controllability_collapse.{png,pdf}` — (a) Normalized $|\det(\mathcal{C})|/b_0^2 = \cos^2\phi\cos^2\theta$ and singular value $\sigma(\mathcal{C}) = \cos\phi\cos\theta/m$ vs. pitch $\theta \in [0^\circ, 90^\circ]$ for $\phi \in \{0^\circ, 30^\circ\}$, showing rank collapse at $90^\circ$; (b) Vertical acceleration loss per $1\;\mathrm{N}$ downdraft across $m \in \{0.75, 0.90, 1.20\}\;\mathrm{kg}$ with an open-loop $s$-plane inset marking the double pole at $s_{1,2} = 0$.
