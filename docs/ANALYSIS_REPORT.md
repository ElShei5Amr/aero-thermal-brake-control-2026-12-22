# Technical Analysis Report: Aero-Thermal Coupled Dynamic Brake-by-Wire (ATP-BBW)

**Date**: 2026-12-22  
**Verification Runtime**: GNU Octave 8.4.0 (500 Hz fixed-step integration); Simulink `.slx` builder provided in `simulink/build_and_run_simulink.m`.

---

## Simple Summary (Problem, Hypothesis, Fix & Result)

- **The Problem**: When a GT3 car brakes from 300 km/h to 75 km/h, aerodynamic downforce vanishes as speed drops, brake discs overheat to 800–1,080 °C and lose friction ("thermal fade"), and standard ABS only reacts *after* a tire starts locking up. Fixed brake bias cannot adapt to any of these changes.
- **Hypothesis**: Predicting live aero-pitch axle weight, boosting hydraulic pressure to offset pad heat fade, and smoothly holding tires at peak grip (~9.5% slip) will cut stopping distance and eliminate ABS lockup pulses.
- **The Fix (`ATP-BBW`)**: A 500 Hz brake-by-wire controller that continuously calculates front/rear tire load (including speed-squared aero + pitch dive), tracks rotor temperature to invert thermal fade, and trims slip right at the Pacejka peak.
- **The Result**: Over a 5-zone heavy braking stint, total braking distance dropped from **1136.96 m to 963.85 m** (**173.11 m saved / -15.23%**), braking time dropped by **3.384 s**, peak deceleration rose from **1.83 g to 2.16 g**, and ABS sawtooth events dropped from **58 to 0**.

---

## 1. Public Data Sources & Benchmark Parameters

1. **Thermal Brake Convection & Radiation** — *Flow and Thermal Analysis of a Racing Car Braking System*, MDPI *Energies* 2022:
   - Source: https://www.mdpi.com/1996-1073/15/8/2934 (DOI: `10.3390/en15082934`)
   - Benchmark physics used: Racing brake discs reach **800–1000 °C** under repeated heavy braking; heat dissipation is governed by speed-dependent forced convection plus Stefan-Boltzmann thermal radiation ($\varepsilon \approx 0.78$), where halving speed reduces disc heat removal by ~25.2%.
2. **Tire Longitudinal Force (Pacejka Magic Formula)** — MathWorks Tire-Road Interaction (Dry Tarmac) & Pacejka '94 formulation:
   - Sources: https://www.mathworks.com/help/sdl/ref/tireroadinteractionmagicformula.html and https://www.edy.es/dev/docs/pacejka-94-parameters-explained-a-comprehensive-guide/
   - Benchmark parameters used: Dry-tarmac racing-slick Magic Formula curve ($B = 10.5$, $C = 1.90$, $E = 0.97$, nominal $\mu_0 = 1.62$ with vertical load sensitivity $k_{\text{load}} = 1.8 \times 10^{-5}\text{ N}^{-1}$).
3. **GT3 Aerodynamics, Geometry & Pitch Sensitivity** — Porsche 911 GT3 / GT3 R & Grand Touring aerodynamic literature:
   - Sources: https://www.racecar-engineering.com/articles/gt/porsche-911-gt3r/, https://newsroom.porsche.com/en_US/2021/products/porsche-911-gt3-technical-fine-tuning-performance-enhancement-24117.html, and https://automotivepapers.com/2023/05/07/aerodynamic-development-of-grand-touring-cars/
   - Benchmark vehicle parameters used: Porsche 911 GT3-class layout with race mass $m = 1320\text{ kg}$, wheelbase $L = 2.46\text{ m}$, $h_{\text{cg}} = 0.46\text{ m}$, static front weight $43\%$, $C_D A = 1.05\text{ m}^2$, and high-downforce $C_L A = 2.45\text{ m}^2$ (synthesized GT3 benchmark, not raw recorded Porsche ECU telemetry).

---

## 2. Flaws Uncovered in Conventional GT3 Braking Systems

1. **Quadratic Aero Decay vs. Static Brake Bias**:
   At $300\text{ km/h}$, aero downforce adds $>4.2\text{ kN}$ of vertical load. By $75\text{ km/h}$, aero downforce drops by $(75/300)^2 = 6.25\%$ of its peak. A fixed mechanical bias (e.g., $63\%$ front) under-utilizes rear grip at high speed and risks rear instability or premature ABS intervention at low speed.
2. **Thermal Pad Fade Blindness**:
   Over consecutive heavy braking zones, rotor temperatures climb past $600\text{--}1000\,^\circ\text{C}$, reducing pad friction $\mu_{\text{pad}}(T)$. Uncompensated hydraulic pressure loses braking torque linearly with fade, lengthening Zone 5 braking distance by **+66.55 m** compared to Zone 1.
3. **Reactive Threshold ABS Sawtooth Losses**:
   Conventional ABS dumps pressure only *after* wheel slip exceeds $\kappa > 0.125$, creating sawtooth torque oscillations (58 events across 5 zones) that hold average deceleration below the Pacejka peak ($\kappa^* \approx 0.095$).

---

## 3. Novel Solution & Governing Equations

We propose **ATP-BBW (Aero-Thermal Predictive Brake-by-Wire)**:

1. **Instantaneous Aero-Pitch Axle Load Observer**:
   $$F_{z,f} = mg\frac{b}{L} + \frac{1}{2}\rho v^2 C_L A \cdot \text{CoP}_f(a_x) + m(-a_x)\frac{h_{cg}}{L}$$
   $$F_{z,r} = mg\frac{a}{L} + \frac{1}{2}\rho v^2 C_L A \cdot (1 - \text{CoP}_f(a_x)) - m(-a_x)\frac{h_{cg}}{L}$$
   where $\text{CoP}_f(a_x) = \min(0.62, \text{CoP}_0 + k_{\text{pitch}} \max(0, -a_x))$ models pitch-dive forward aero shift.

2. **Coupled Rotor Thermal Observer & Inverse Fade Compensator**:
   $$m_{\text{rot}} c_p \frac{dT}{dt} = T_{\text{act}} \omega - h_{\text{conv}}(v) A_{\text{rot}}(T - T_{\text{amb}}) - \varepsilon \sigma A_{\text{rot}}(T_K^4 - T_{\text{amb},K}^4)$$
   Commanded torque is scaled by $1 / \hat{\mu}_{\text{pad}}(T)$ to maintain constant effective tire torque despite pad fade.

3. **Optimal-Slip Feedforward + Sliding-Mode Trim**:
   $$T_{\text{cmd},i} = \frac{F_{z,i}\,\hat{\mu}_{\text{load}}(F_{z,i})\,R_w \cdot \big(1 + k_s(\kappa^* - \kappa_i)\big)}{\hat{\mu}_{\text{pad}}(T_i)}$$

---

## 4. Simulink Model Architecture

```mermaid
flowchart LR
    V["Vehicle Speed v"] --> AERO["Aero Drag & Downforce (0.5*rho*v^2)"]
    AERO --> OBS["Aero-Pitch Load & Thermal Observer"]
    OBS --> CTRL["ATP-BBW Optimal Slip & Fade Compensator"]
    CTRL --> HYD["Hydraulic Actuator Lag (tau = 0.025 s)"]
    HYD --> TIRE["Pacejka Magic Formula Tire (F_x)"]
    TIRE --> DYN["Vehicle & Wheel Dynamics Integrator"]
    DYN --> V
```

---

## 5. Verified Virtual Physics A/B Test Results

5 consecutive heavy braking zones ($300\text{ km/h} \to 75\text{ km/h}$) separated by $18\text{ s}$ cooling straights at $240\text{ km/h}$:

| Zone | Baseline Dist (m) | ATP-BBW Dist (m) | Distance Saved (m) | Baseline Peak $T_f$ (°C) | ATP-BBW Peak $T_f$ (°C) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | 200.45 | **177.36** | **-23.09** | 448.2 | 461.2 |
| 2 | 202.52 | **179.35** | **-23.17** | 691.6 | 717.4 |
| 3 | 219.52 | **192.83** | **-26.70** | 871.0 | 901.1 |
| 4 | 247.46 | **204.37** | **-43.09** | 992.7 | 1013.2 |
| 5 | 267.00 | **209.93** | **-57.07** | 1072.0 | 1079.6 |
| **Total** | **1136.96** | **963.85** | **-173.11 (-15.23%)** | **1072.0** | **1079.6** |

- **Total Braking Time Saved**: `3.384 s` (`22.640 s` → `19.256 s`)
- **Peak Deceleration**: `1.83 g` → `2.16 g`
- **ABS Sawtooth Events**: `58` → `0`
