# Aero-Thermal Coupled Dynamic Brake-by-Wire & Pitch-Aware Slip Control (ATP-BBW)

Independent motorsport & vehicle dynamics research exploring **coupled aerodynamic downforce decay, pitch-induced Center-of-Pressure (CoP) shift, Pacejka tire load sensitivity, and thermal brake rotor fade** in GT3 endurance braking.

## Repository Structure

- `matlab/run_virtual_test.m` — Full 500 Hz longitudinal vehicle, Pacejka Magic Formula tire, aero-pitch, and convective+radiative rotor thermal physics simulation (MATLAB & GNU Octave compatible).
- `simulink/build_and_run_simulink.m` — Programmatic Simulink model builder (`new_system`, `add_block`, `add_line`, `set_param`, `sim`) that generates `gt3_atp_bbw_model.slx`.
- `data/ab_test_summary.csv` — Verified per-zone numerical output from the 5-zone A/B virtual physics test.
- `docs/ANALYSIS_REPORT.md` — Complete technical report covering public data sources, flaws in conventional braking models, governing equations, Simulink architecture, and verified A/B results.

## Key Verified Results (5-Zone 300 → 75 km/h Stint)

Executed numerically in **GNU Octave 8.4.0** (`octave --no-gui --eval "addpath('matlab'); run_virtual_test"`):

| Metric | Baseline (Fixed 63% Bias + Reactive ABS) | ATP-BBW (Aero-Thermal Predictive) | Improvement |
| :--- | :---: | :---: | :---: |
| **Total Braking Distance (5 zones)** | 1136.96 m | **963.85 m** | **-173.11 m (-15.23%)** |
| **Total Braking Time (5 zones)** | 22.640 s | **19.256 s** | **-3.384 s** |
| **Zone 5 Distance (Heavy Thermal Fade)** | 267.00 m | **209.93 m** | **-57.07 m** |
| **Peak Deceleration** | 1.83 g | **2.16 g** | **+0.33 g** |
| **ABS Sawtooth Cycling Events** | 58 | **0** | **Eliminated** |

## Running Locally

### In GNU Octave or MATLAB
```matlab
addpath('matlab');
run_virtual_test
```

### Generate the Simulink `.slx` Model (MATLAB/Simulink)
```matlab
addpath('simulink');
build_and_run_simulink
```
