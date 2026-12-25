# QuarterCarSuspension

![Concept illustration of a quarter-car suspension prototype with data acquisition](1798223684042_image.png)

**A multiphysics 2-DOF quarter-car suspension library in Modelica**, comparing a thermally degrading passive damper with a semi-active magnetorheological (MR) damper under clipped-optimal control.

![Modelica](https://img.shields.io/badge/Modelica-MSL%204.0.0-blue) ![License](https://img.shields.io/badge/License-MIT-green) ![Status](https://img.shields.io/badge/Status-Work%20in%20progress-orange)

## Table of contents

- [Overview](#overview)
- [Features](#features)
- [Architecture](#architecture)
- [Mathematical model](#mathematical-model)
- [Package structure](#package-structure)
- [Getting started](#getting-started)
- [Main parameters](#main-parameters)
- [Current results](#current-results)
- [Known limitations](#known-limitations)
- [Roadmap](#roadmap)
- [References](#references)
- [License](#license)

## Overview

The library models one corner of a passenger sedan: a sprung mass (chassis), an unsprung mass (wheel assembly), a progressive suspension spring, bump stops and a nonlinear tire that can lose contact with the road. Two architectures share the same plant model and road input:

| Assembly | Damper | Control |
|---|---|---|
| `PassiveThermalQuarterCar` | Asymmetric passive damper with viscosity fade | None |
| `SemiActiveBoucWenLQR` | Bouc-Wen MR damper with RL coil and viscosity fade | Washout velocity observer + clipped-optimal state feedback |

## Features

- **Nonlinear mechanics:** cubic progressive spring, jounce/rebound bump stops, unilateral tire contact (lift-off).
- **Electromagnetics:** RL coil dynamics with voltage and current saturation.
- **Hysteresis:** current-dependent Bouc-Wen model of the MR damper.
- **Thermal effects:** lumped one-node energy balance with exponential viscosity fade.
- **Control:** clipped-optimal law that energizes the coil only when the demanded force is dissipative.
- **Estimation:** leaky (washout) integrator for the sprung mass velocity.
- **Road profiles:** raised-cosine speed bump and deterministic multi-sine road based on ISO 8608 classes A to D.
- **Metrics:** weighted RMS acceleration (approximation of ISO 2631-1 Wk), RMS dynamic load ratio and peak suspension travel.

## Architecture

```mermaid
flowchart LR
    R[Road profile] --> T[Nonlinear tire]
    T <--> U[Unsprung mass]
    U <--> S[Spring + bump stops + damper]
    S <--> B[Sprung mass]
    B -- acceleration --> O[Washout observer]
    O -- velocity estimate --> C[Clipped-optimal controller]
    U -- states --> C
    B -- displacement --> C
    C -- coil voltage --> S
    B --> K[KPI evaluator]
    T --> K
```

## Mathematical model

Displacements are measured from the reference position; $z_r$ is the road input, $F_s$ the spring force, $F_d$ the damper force, $F_{bs}$ the bump stop force and $F_t$ the tire force.

$$m_s \ddot z_s = -F_s - F_d - F_{bs} + F_{pre} - m_s g$$

$$m_u \ddot z_u = F_t + F_s + F_d + F_{bs} - F_{pre} - m_u g$$

**Spring** ($x = z_s - z_u$): $F_s = k_s x + k_{s3} x^3$, with preload $F_{pre} = m_s g$.

**Tire:** $F_t = \max(0,\ k_{t1}\delta + k_{t3}\delta^3 - c_t(\dot z_u - \dot z_r))$ for $\delta > 0$, and zero otherwise.

**RL coil:** $L \dot I + R I = V$

**Bouc-Wen hysteresis:**

$$\dot z = -\gamma |\dot x| z |z|^{n-1} - \beta \dot x |z|^n + A \dot x$$

$$F_d = c_0(I, T) \ \dot x + k_0 x + \alpha(I) \  z$$

**Thermal node:** $C_{th}\dot T = \max(0, F_d \dot x) - G_{amb}(T - T_{amb})$, with viscous damping scaled by $e^{-\beta_{th}(T - T_{amb})}$.

**Controller:** $F^{\star} = -(K_1 z_s + K_2 \hat v_s + K_3 z_u + K_4 v_u)$. The coil voltage is $\min(V_{max}, V_{max}|F^{\star}|/F_{sat})$ when $F^{\star}(\hat v_s - v_u) < 0$, and zero otherwise.

> The gains are fixed, manually specified values in an LQR state-feedback structure. The library does not solve the Riccati equation.

## Package structure

```text
QuarterCarSuspension
├── Parameters     VehicleParams, MRDamperParams
├── Components     NonlinearSpring, AsymmetricThermalDamper, BoucWenMRDamper,
│                  BumpStop, NonlinearTireModel, ISO2631PerformanceMetrics
├── Controllers    WashoutVelocityObserver, ClippedOptimalLQR
├── RoadProfiles   SpeedBump, ISO8608Road
├── Assemblies     PartialQuarterCar, PassiveThermalQuarterCar, SemiActiveBoucWenLQR
└── Experiments    CompareSpeedBump, CompareSevereISO8608ClassD
```

## Getting started

**Requirements:** a Modelica tool and the Modelica Standard Library 4.x.

```bash
git clone https://github.com/ailton-santos/QuarterCarSuspension.git
```

1. Open `QuarterCarSuspension.mo` in your Modelica tool.
2. Simulate one of the experiments:

| Experiment | Scenario | Stop time |
|---|---|---|
| `Experiments.CompareSpeedBump` | 8 cm speed bump at 30 km/h | 4 s |
| `Experiments.CompareSevereISO8608ClassD` | ISO 8608 class D road at 60 km/h | 30 s |

3. Compare `passive.kpi.*` with `semi_active.kpi.*`.

**Tested with:** rumoca 0.11.1 and MSL 4.0.0. OpenModelica and Dymola have not been tested yet.

## Main parameters

| Parameter | Value | Unit |
|---|---|---|
| Sprung / unsprung mass | 320 / 45 | kg |
| Spring stiffness (linear / cubic) | 22 000 / 5.0e6 | N/m, N/m³ |
| Passive damping (compression / rebound) | 1200 / 2400 | N·s/m |
| Tire stiffness (linear / cubic) | 190 000 / 1.5e8 | N/m, N/m³ |
| Coil resistance / inductance | 5.0 / 0.04 | Ω, H |
| Maximum voltage / current | 12 / 2 | V, A |
| Controller gains K1..K4 | 1850, 3400, -950, -450 | N/m, N·s/m |

## Current results

Values at the end of each simulation (bold marks the better value):

| Scenario | Metric | Passive | Semi-active |
|---|---|---|---|
| Speed bump | Weighted RMS acceleration (m/s²) | **2.17** | 3.78 |
| Speed bump | RMS dynamic load ratio | **0.19** | 0.34 |
| Speed bump | Peak suspension travel (mm) | 71.7 | **67.1** |
| Speed bump | Damper fluid temperature (K) | 299.3 | 299.9 |
| Class D road | Weighted RMS acceleration (m/s²) | **3.34** | 8.30 |
| Class D road | RMS dynamic load ratio | **0.56** | 0.77 |
| Class D road | Peak suspension travel (mm) | 80.3 | **50.7** |
| Class D road | Damper fluid temperature (K) | 320.1 | 331.0 |

**Interpretation:** with the present parameters, the semi-active configuration reduces suspension travel but **performs worse than the passive baseline in ride comfort and road holding**. The controller and damper parameters still need tuning.

## Known limitations

- **High MR yield force:** with the current Bouc-Wen parameters the hysteretic force is about 1.6 kN with the coil off and can exceed 20 kN at maximum current, which is very stiff for a 320 kg corner.
- **Initial tire imbalance:** the static tire offset uses the linear stiffness only, so the cubic term adds about 1 kN of unbalanced force at t = 0.
- **Comfort filter:** the transfer function approximates the ISO 2631-1 Wk curve and is not a certified implementation.
- **Fixed gains:** no LQR synthesis is performed.
- **Peak tracker:** peak suspension travel is tracked with a 1 ms first-order lag.

## Roadmap

- [ ] Recalibrate the Bouc-Wen parameters against MR damper data
- [ ] Synthesize the LQR gains from the linearized plant
- [ ] Solve the static tire equilibrium including the cubic term
- [ ] Validate with OpenModelica and Dymola
- [ ] Add result plots

## References

- ISO 2631-1:1997, Mechanical vibration and shock: evaluation of human exposure to whole-body vibration.
- ISO 8608:2016, Mechanical vibration: road surface profiles.
- Wen, Y. K. (1976). Method for random vibration of hysteretic systems. *Journal of the Engineering Mechanics Division*, 102(2), 249-263.

## License

Released under the [MIT License](LICENSE).

## Author

**Ailton José dos Santos** ([@ailton-santos](https://github.com/ailton-santos))
