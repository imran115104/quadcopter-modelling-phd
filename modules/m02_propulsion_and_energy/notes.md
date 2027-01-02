# Module 02: Propulsion, Statistical SysID, Dynamic LiPo & Design Pareto — Verification Notes

**Environment:** MATLAB `26.1.0.3312084 (R2026a) Update 4` (Statistics and Machine Learning Toolbox, Optimization Toolbox, ODE45 Events, MATLAB Test)  
**Shared Package Modules:** `+drone/rotor_model.m`, `+drone/momentum_power.m`, `+drone/simulate_lipo_discharge.m`  
**Scripts & Tests:** `modules/m02_propulsion_and_energy/run_module02.m`, `tests/TestModule02Propulsion.m`  
**Static Analysis:** `0` MATLAB Code Analyzer warnings across all 5 files.

---

## 1. Regression Check — Lesson 1 (`runtests('tests/TestModule01Physics.m')`)

**Summary:** `8 Passed, 0 Failed, 0 Incomplete` (`0.35 s`) — Lesson 1 remains 100% green.

---

## 2. Experiment A — Statistical Rotor System ID & Validation (Chapter 3)

```text
============================================================================================
EXPERIMENT A: STATISTICAL ROTOR SYSTEM ID & VALIDATION (CHAPTER 3)
============================================================================================
Worked Ex. 3.1: T_max_rotor = 3.6787 N | kf_datasheet = 1.7975e-05 | omega_h = 319.67 rad/s | TWR = 2.00
Ch. 3 Stage 5 Yaw Trim (w1,3 = 330.0 rad/s): w2,4 = 308.99 rad/s | T_tot = 7.3575 N | Q_net = 9.6660e-03 N*m

Estimator                     kf [N*s^2/r^2]        95% Confidence Interval    RMSE [mN]
----------------------------------------------------------------------------------------
Zero-Intercept OLS             1.805081e-05  [ 1.79102e-05,  1.81914e-05]        14.75
Heteroscedastic WLS (1/w^4)    1.810074e-05  [ 1.77250e-05,  1.84765e-05]        14.49
Unconstrained OLS (k0+kf*w^2)   1.805259e-05  [ 1.77704e-05,  1.83347e-05]        16.16
LOO OLS (excl. 4000 rpm)       1.799462e-05  [ 1.77942e-05,  1.81951e-05]        14.62

Unconstrained intercept k0 = -0.0002 N, 95% CI [-0.0276, +0.0272] N, p-value (H0: k0=0) = 0.9850
Cal/Val Split (train 1000-3000, test 3500-4000 rpm):
  OLS kf_cal = 1.810372e-05 -> OOS RMSE = 20.23 mN (pred: 2.432, 3.176 N vs meas: 2.403, 3.178 N)
  WLS kf_cal = 1.813978e-05 -> OOS RMSE = 23.80 mN (pred: 2.437, 3.183 N vs meas: 2.403, 3.178 N)
LOO Sensitivity (drop 4000 rpm): OLS shift = -0.311%, WLS shift = -0.013%
```

**Key Findings:**
- Unconstrained regression yields $k_0 = -0.0002\;\mathrm{N}$ with $p = 0.9850$, strongly validating the zero-intercept physical law $T(0) = 0$.
- Dropping the highest-leverage point (`4000 rpm`) shifts OLS by `-0.311%` versus only `-0.013%` for heteroscedastic WLS ($w_k = 1/\omega_k^4$), a `24x` reduction in leverage sensitivity.

---

## 3. Experiment B — Static vs. Dynamic ODE45 LiPo Voltage-Sag Endurance (Chapter 4)

```text
============================================================================================
EXPERIMENT B: STATIC VS. DYNAMIC ODE45 LIPO VOLTAGE-SAG ENDURANCE (CHAPTER 4)
============================================================================================
Worked Ex. 4.1 (Std Hover): v_h = 3.8492 m/s | P_ideal = 28.3207 W | P_elec = 62.9348 W | t_stat = 18.6250 min | I = 5.6698 A
Thermal Hover (0.90 kg):    t_stat = 14.1685 min | Endurance loss = 23.9274% | Max extra (TWR>=1.5) = 0.25 kg
Glauert Climb (vc = 2 m/s): v_i = 2.9770 m/s | P_ideal = 36.6183 W | P_elec = 81.3740 W | Mult = 1.2930x

Build                  v_c   R_cell    t_stat     t_dyn     Loss  P_joule    V_end  Stop Reason    
------------------------------------------------------------------------------------------------
Standard (0.75 kg)     0.0    0.020     18.62     18.03     3.2%    2.06W    3.44V  soc_limit      
Standard (0.75 kg)     0.0    0.050     18.62     11.63    37.6%    5.56W    3.30V  voltage_cutoff 
Standard (0.75 kg)     0.0    0.100     18.62      1.62    91.3%   11.06W    3.30V  voltage_cutoff 
Standard (0.75 kg)     1.0    0.020     16.36     15.77     3.6%    2.70W    3.42V  soc_limit      
Standard (0.75 kg)     1.0    0.050     16.36      6.91    57.8%    7.14W    3.30V  voltage_cutoff 
Standard (0.75 kg)     1.0    0.100     16.36      0.94    94.3%   14.76W    3.30V  voltage_cutoff 
Standard (0.75 kg)     2.0    0.020     14.40     13.81     4.1%    3.51W    3.40V  soc_limit      
Standard (0.75 kg)     2.0    0.050     14.40      4.04    72.0%    9.11W    3.30V  voltage_cutoff 
Standard (0.75 kg)     2.0    0.100     14.40      0.36    97.5%   19.73W    3.30V  voltage_cutoff 
Thermal  (0.90 kg)     0.0    0.020     14.17     13.57     4.2%    3.64W    3.40V  soc_limit      
Thermal  (0.90 kg)     0.0    0.050     14.17      3.75    73.6%    9.40W    3.30V  voltage_cutoff 
Thermal  (0.90 kg)     0.0    0.100     14.17      0.29    98.0%   20.47W    3.30V  voltage_cutoff 
Thermal  (0.90 kg)     1.0    0.020     12.59     11.99     4.8%    4.67W    3.38V  soc_limit      
Thermal  (0.90 kg)     1.0    0.050     12.59      2.45    80.5%   11.89W    3.30V  voltage_cutoff 
Thermal  (0.90 kg)     1.0    0.100     12.59      0.00   100.0%   27.49W    3.24V  voltage_cutoff 
Thermal  (0.90 kg)     2.0    0.020     11.20     10.60     5.4%    5.97W    3.35V  soc_limit      
Thermal  (0.90 kg)     2.0    0.050     11.20      1.51    86.5%   15.00W    3.30V  voltage_cutoff 
Thermal  (0.90 kg)     2.0    0.100     11.20      0.00   100.0%   38.98W    3.06V  voltage_cutoff 
```

---

## 4. Experiment C — Constrained `fmincon` Multi-Objective Design Optimization

Constraints enforced: dynamic endurance $t_{\mathrm{dyn}} \ge 12.0\;\mathrm{min}$, $\mathrm{TWR} \ge 1.50$, and terminal voltage $V_{\mathrm{term}} \ge 3.40\;\mathrm{V/cell}$.

```text
============================================================================================
EXPERIMENT C: CONSTRAINED fmincon DESIGN OPTIMIZATION (t >= 12 min, TWR >= 1.50, V >= 3.4 V)
============================================================================================
Prop      Battery      dm_batt   dm_max*    m_tot*     TWR*      t_dyn*  Binding Limit 
----------------------------------------------------------------------------------------
8 in      3S 2.2 Ah     0.000      N/A      N/A      N/A        N/A  Infeasible (<12m)
8 in      4S 2.2 Ah     0.062      N/A      N/A      N/A        N/A  Infeasible (<12m)
8 in      4S 3.3 Ah     0.165    0.083    0.998    1.504     12.00 m  TWR & Endur.  
10 in     3S 2.2 Ah     0.000    0.002    0.752    1.994     12.00 m  t >= 12.0 min 
10 in     4S 2.2 Ah     0.062    0.099    0.911    1.646     12.00 m  t >= 12.0 min 
10 in     4S 3.3 Ah     0.165    0.085    1.000    1.500     21.06 m  TWR >= 1.50   
12 in     3S 2.2 Ah     0.000    0.099    0.849    1.766     12.00 m  t >= 12.0 min 
12 in     4S 2.2 Ah     0.062    0.188    1.000    1.500     13.57 m  TWR >= 1.50   
12 in     4S 3.3 Ah     0.165    0.085    1.000    1.500     27.92 m  TWR >= 1.50   
```

---

## 5. Formal Unit Test Suite (`runtests('tests/TestModule02Propulsion.m')`)

**Summary:** `9 Passed, 0 Failed, 0 Incomplete` (`0.34 s`)

| Test Case | Passed | Failed | Incomplete | Duration (s) |
| :--- | :---: | :---: | :---: | :---: |
| `TestModule02Propulsion/testSiUnitConversionAnd91_2xBug` | `true` | `false` | `false` | `0.11089` |
| `TestModule02Propulsion/testWorkedExample3_1` | `true` | `false` | `false` | `0.00675` |
| `TestModule02Propulsion/testTable3_1OlsFitAndResidualMinimum` | `true` | `false` | `false` | `0.03723` |
| `TestModule02Propulsion/testChapter3Stage5PureYawTrim` | `true` | `false` | `false` | `0.02971` |
| `TestModule02Propulsion/testWorkedExample4_1` | `true` | `false` | `false` | `0.00705` |
| `TestModule02Propulsion/testThermalCameraLossAndMaxExtraPayload` | `true` | `false` | `false` | `0.00337` |
| `TestModule02Propulsion/testGlauertClimbPowerAt2ms` | `true` | `false` | `false` | `0.00194` |
| `TestModule02Propulsion/testDynamicLipoVoltageSagAndZeroResistanceLimit` | `true` | `false` | `false` | `0.03991` |
| `TestModule02Propulsion/testWlsHeteroscedasticEstimatorConsistency` | `true` | `false` | `false` | `0.10305` |

---

## 6. Generated Publication Figures (`modules/m02_propulsion_and_energy/figures/`)

All 3 figures exported as both **600 DPI PNG** and **vector PDF** (`ContentType="vector"`) using `tiledlayout`, Okabe-Ito palette, and LaTeX interpreters:

1. `fig04_rotor_sysid_diagnostics.{png,pdf}` — (a) Thrust-stand square-law fit, 95% OLS CI band, calibration (`1000–3000 rpm`) vs. held-out validation (`3500–4000 rpm`) split; (b) OLS vs. WLS residual stems + 95% CI comparison inset (`OLS`, `WLS`, `Free k0`, `LOO`).
2. `fig05_dynamic_lipo_discharge.{png,pdf}` — (a) Dynamic ODE45 $V_{\mathrm{term}}(t)$ and $\mathrm{SoC}(t)$ trajectories comparing Standard vs. Thermal builds across $R_{\mathrm{int}} \in \{0.02, 0.05, 0.10\}\;\Omega/\mathrm{cell}$ against static Chapter 4 limits; (b) Glauert climb power multiplier $P(v_c)/P(0)$ and mean $I^2 R_{\mathrm{pack}}$ Joule heating breakdown at $v_c = 0, 1, 2\;\mathrm{m/s}$.
3. `fig06_design_pareto_frontier.{png,pdf}` — (a) Dynamic endurance vs. extra payload across prop diameters ($8^{\prime\prime}, 10^{\prime\prime}, 12^{\prime\prime}$) and battery packs (`3S 2.2 Ah`, `4S 2.2 Ah`, `4S 3.3 Ah`) with `12.0 min` mission floor and `fmincon` optima; (b) Multi-objective Pareto frontier linking dynamic endurance directly to Module 1 Figure 3b gust sensitivity $1/m$ and the $\mathrm{TWR} \ge 1.50$ feasibility boundary.

---

## 7. Simscape Battery Cross-Validation (`quad_lipo_companion.slx`)

**Shared Parameter Source:** `+drone/lipo_pack_params.m` (`soc_vec = 0:0.1:1`, `v_oc_cell` from `3.300 V` to `4.200 V`, exact `3.7000 V/cell` mean over `[0.20, 1.00]`, consumed identically by both `+drone/simulate_lipo_discharge.m` and `quad_lipo_companion.slx`).  
**Verified R2026a Simscape Blocks:** `batt_lib/Cells/Battery (Table-Based)`, `fl_lib/Electrical/Electrical Sources/Controlled Current Source`, `fl_lib/Electrical/Electrical Sensors/Voltage Sensor`, `fl_lib/Electrical/Electrical Elements/Electrical Reference`, `fl_lib/Thermal/Thermal Elements/Convective Heat Transfer`, `fl_lib/Thermal/Thermal Sources/Temperature Source`, `fl_lib/Thermal/Thermal Sensors/Temperature Sensor`, `nesl_utility/Solver Configuration`, `nesl_utility/Simulink-PS Converter`, `nesl_utility/PS-Simulink Converter`.  
**Solver:** `ode23t` (`RelTol = 1e-6`, `MaxStep = 1.0 s`).

### Stage A Parity Check (Isothermal Pure-$R_0$: ODE45 vs. Simscape)

```text
====================================================================================================
STAGE A PARITY CHECK: ODE45 (+drone/simulate_lipo_discharge) VS. SIMSCAPE BATTERY (Isothermal R0)
====================================================================================================
Case                t_ODE[min]  t_SIM[min]  |dt|[min]   V0_O[V]   V0_S[V]  Vend_O[V]  Vend_S[V]  RMS_V[mV]
----------------------------------------------------------------------------------------------------
Standard (0.75 kg)     17.5638     17.5638    0.00000   12.0517   12.0517    10.0205    10.0205     0.009
Thermal  (0.90 kg)     10.9257     10.9257    0.00000   11.8681   11.8681     9.9000     9.9000     0.037

Additional Stage A Parity Metrics:
  Standard (0.75 kg): RMS(SoC_ode45 - SoC_simscape) = 0.0000% | Max |Delta V| = 0.241 mV
  Thermal  (0.90 kg): RMS(SoC_ode45 - SoC_simscape) = 0.0000% | Max |Delta V| = 1.269 mV
```

### Stage B Physical Elevation (1-RC Polarization + Convective Thermal Mass)

```text
====================================================================================================
STAGE B PHYSICAL ELEVATION: 1-RC POLARIZATION (R1=0.015 Ohm/cell, tau1=25 s) + CONVECTIVE THERMAL
====================================================================================================
Mission: Thermal 0.90 kg, three 20 s climbs at v_c = 2.0 m/s spaced 3 min apart ([30-50], [210-230], [390-410] s)
  Pure-R0 Pulsed Endurance: 6.500 min | Final SoC = 60.28% | Final V_term = 9.900 V
  Stage B 1-RC Endurance:   3.500 min | Final SoC = 78.59% | Final V_term = 9.900 V
  Thermal Response: T_pack(0) = 25.00 deg C -> T_pack(end) = 33.54 deg C (Delta T = +8.54 deg C)
  Ohmic Joule Power I^2*R0: hover = 5.20 W | peak during 2 m/s climb = 10.07 W

Pulse     V_min R0 [V]  V_min 1RC[V]  Extra Sag[mV]   Peak Rebd[mV]
--------------------------------------------------------------------
Pulse 1        11.0717       10.6842          387.5           229.7
Pulse 2   (onset at t = 210.0 s triggered 9.90 V voltage cutoff)
Pulse 3   (cutoff occurred at t = 210.0 s before pulse)
```

### Formal Simscape Cross-Validation Test Suite (`runtests('tests/TestModule02Simscape.m')`)

**Summary:** `3 Passed, 0 Failed, 0 Incomplete` (Full repository regression `runtests('tests')`: **`20 Passed, 0 Failed, 0 Incomplete`**)

| Test Case | Passed | Failed | Incomplete | Duration (s) |
| :--- | :---: | :---: | :---: | :---: |
| `TestModule02Simscape/testStageAStandardHoverParity` | `true` | `false` | `false` | `3.19100` |
| `TestModule02Simscape/testStageAThermalHoverParity` | `true` | `false` | `false` | `0.82963` |
| `TestModule02Simscape/testStageBThermalAnd1RcSagSanity` | `true` | `false` | `false` | `3.01789` |

### Additional Cross-Validation Figures
- `figures/fig07a_simscape_block_diagram.png` — 300 DPI auto-arranged `quad_lipo_companion.slx` block diagram.
- `figures/fig07_ode45_vs_simscape_battery.{png,pdf}` — 2×2 Okabe-Ito publication plate comparing Stage A voltage overlay, millivolt discrepancy trace, Stage B pulsed-climb 1-RC sag/rebound (with Pulse 1 zoom inset), and pack temperature rise + Ohmic heating $I^2 R_0$.
