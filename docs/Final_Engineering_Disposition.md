# WIND-PITCH | Final Engineering Disposition

**Project:** Actuator-Constrained Wind-Turbine Pitch Control: Speed Regulation versus Structural Fatigue  
**Status:** Completed simulation research campaign; **research candidate retained, deployment not approved**  
**Study basis:** NREL 5-MW reference turbine; MATLAB/Simulink plant studies; OpenFAST 5.0.0, TurbSim, and ROSCO v2.10.6 comparative simulations  
**Evidence cut-off:** Phase 8F publication-source recovery, 30 November 2026

## Executive decision

The proposed *rate-aware anti-windup plus 0.4-second acceleration lead* controller reduced rotor-speed RMS error relative to a **retuned conventional ROSCO R4 baseline** under the specified 0.30-second first-order pitch-actuator lag and ±2°/s rate constraint. This improvement was repeatable in six matched turbulent wind realizations at both 15 and 18 m/s. However, it consistently increased collective-pitch travel and, at 18 m/s, increased tower-base short-term fatigue-equivalent loading. The tested controller therefore **does not qualify as a generally superior or deployment-ready replacement**.

## Research question and scope

> How much collective-pitch actuator capability is needed for acceptable above-rated rotor-speed regulation, and how far can controller modifications compensate for a slower rate-limited actuator?

Two complementary approaches were used:

1. **MATLAB/Simulink reduced-order studies**: nonlinear rotor dynamics, aerodynamic coefficient map, local linearization, pitch-actuator dynamics, fixed and scheduled PI control, generator modeling, and deterministic step disturbances. These were used to study mechanisms and actuator-capability sensitivity.
2. **OpenFAST + ROSCO turbulent comparisons**: full reference turbine dynamics with matched turbulent wind fields, frozen baseline R4 and source-modified ROSCO controllers. These provided the principal comparative aeroelastic and structural-load evidence.

The two model levels do **not** implement identical plants, disturbance histories, or all controller details; their output metrics are not interchangeable.

## Frozen turbulent-wind comparison

| Metric: AW + Lead relative to R4 | 15 m/s, six seeds | 18 m/s, six seeds |
|---|---:|---:|
| Rotor-speed RMS error | **−22.55%** | **−26.21%** |
| Peak overspeed (mean of seedwise peaks) | −23.41% | −22.05% |
| Generator-power standard deviation | −2.24% | −16.35% |
| Collective-pitch travel | **+15.88%** | **+37.00%** |
| RMS collective-pitch rate | +7.60% | +32.66% |
| Blade-root moment DEL, m = 10 | +0.02% | **+1.71%** |
| Tower-base moment DEL, m = 4 | −2.49% (inconclusive) | **+9.30%** |

Each realization used a 600-second evaluation interval and matched turbulent inflow between controllers. Percentages are ratios of six-seed mean metrics, not averages of individual percentage changes.

**Uncertainty and consistency.** At 15 m/s, the RMS speed-error improvement occurred in 6/6 seeds; the paired descriptive 95% bootstrap interval for percentage change was **[−25.8%, −19.6%]**. At 18 m/s the improvement occurred in 6/6 seeds, with interval **[−28.9%, −23.0%]**. The 18 m/s tower DEL increase occurred in 6/6 seeds and had interval **[+5.7%, +13.4%]**. The 15 m/s tower DEL interval **[−5.8%, +1.3%]** crossed zero, so that loading effect is inconclusive. These short-sample bootstrap intervals are descriptive, not IEC design-load confidence statements.

**Provisional speed gate.** The modified controller's six-seed mean peak overspeed was approximately **6.056% at 15 m/s** and **7.093% at 18 m/s**, both above the project's *provisional*, non-certified 5% overspeed screening target. An improvement relative to baseline does not imply the absolute screen was met.

## Actuator-capability finding from MATLAB/Simulink

The Phase 5A data include **144 cases** formed by four wind-step scenarios, two controller families, three actuator lag settings and six rate limits. The Phase 5B feasibility summary groups these into **36 controller/lag/rate configurations**; **none passed all four provisional scenarios**.

The later Phase 5C2 deterministic 15→17 m/s Rev B comparison reported peak overspeed of approximately **7.296% at 1°/s**, **9.736% at 0.5°/s**, and **14.644% at 0.25°/s**. These values establish sensitivity under that simplified model and disturbance, not universal hardware pitch-rate requirements.

The full-turbine study at ±2°/s demonstrates that a controller modification can improve regulation *without increasing the modeled pitch-rate ceiling*, but **does not establish 2°/s as an adequate minimum actuator capability** over the complete operating envelope or prove actuator motor/thermal feasibility.

## Structural-load diagnostic

At 18 m/s the modified controller increased mean tower-base DEL by 9.30%, and tower-moment variance within **0.05–0.15 Hz** increased by **94.71%** relative to R4; both quantities were larger in 6/6 matched realizations. A preceding one-seed spectral comparison indicated that the higher tower response was not concentrated at the reference ~0.324 Hz first fore-aft tower band. The low-frequency increase is a **repeatable spectral association**, not proof that the lead term causes the additional loading through a specific physical mechanism.

At 22 m/s, the one-seed operating-envelope pilot had rolling 10-second wind averages above 25 m/s in roughly 8.47% of windows. Two of six 18 m/s seeds had brief such excursions. No validated cut-out, shutdown, safety fault response or turbine operational limit has been demonstrated.

## Verification record

- Retuned conventional controllers eliminated the earlier unfair pre-step oscillation comparison.
- Controller-source patch reconstruction against ROSCO v2.10.6: **verified**. The CMake source-directory relationship is confirmed; a clean, independent source-to-binary reproducibility test remains outstanding.
- Matching wind histories, frozen controller files and paired seed structure: **verified in OpenFAST phases 7G and 7L**.
- Numerical pitch-rate diagnostic: **resolved**. The compressed-output peaks just above 2.03°/s reduced to approximately 2.000122°/s when verified with uncompressed output. This supports numerical-limit compliance within resolution, not physical hardware qualification.
- Rainflow DELs are **short-term relative metrics with stated exponent m and equivalent-cycle normalization**, without a complete lifetime design-load or mean-stress assessment.
- MATLAB and Simulink sources are recovered and archived; their `.slx` containers were structurally inspected. **Fresh model execution in MATLAB after recovery has not been performed.**

## Decision table

| Acceptance dimension | Outcome | Decision basis |
|---|---|---|
| Rotor-speed error reduction relative to this R4 baseline | **Supported** | Six paired realizations at 15 and 18 m/s |
| Provisional absolute overspeed screen | **Not satisfied as demonstrated** | Six-seed mean peaks exceed 5%; per-seed compliance not established |
| Pitch-actuator movement non-inferiority | **Not supported** | Travel rises at both wind speeds |
| Tower-base fatigue-load non-inferiority at 18 m/s | **Not supported** | +9.30% DEL, 6/6 worse |
| Pitch-rate numerics | **Pass within output precision** | High-precision OpenFAST audits |
| Full operating-envelope and shutdown behavior | **Open** | Limited wind conditions, no safety/shutdown validation |
| Actuator motor torque/power, temperature, wear and reliability | **Open** | Not modeled or experimentally validated |
| Independent clean build, MATLAB rerun, complete input deck | **Open** | Publication reproducibility limitations |

**Final disposition:** Accept the controller as a **research demonstration of improved speed regulation under constrained pitch dynamics**, with explicitly quantified actuator-duty and load penalties. Reject any claim that it is a generally improved industrial wind-turbine controller or is ready for field deployment. A future research extension could consider load-aware compensation, but that is not required to close this present comparative study.
