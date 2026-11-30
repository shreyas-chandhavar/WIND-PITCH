# WIND-PITCH | MATLAB–ROSCO–OpenFAST Traceability

This note links the recovered MATLAB/Simulink files to the later ROSCO/OpenFAST evidence without treating the two models as numerically interchangeable.

| Investigation | Primary recovered files | Evidence and limitations |
|---|---|---|
| Reference parameters and aero map | `WIND_PITCH_Parameters.m`, `WIND_PITCH_Aero_Import.m`, `WIND_PITCH_AeroData_v01.mat`, `Cp_Ct_Cq.NREL5MW.txt` | Parameter definition, aerodynamic lookup and internal checks. Lookup-file source and licensing require repository attribution review. |
| Nonlinear model and local linearization | `WIND_PITCH_AeroPlant_v04_Auto.slx`, `WIND_PITCH_Phase3_LocalLinearModel.m`, `WIND_PITCH_Phase3B_LocalVsNonlinear_FIXED.m` | Plant mechanism, linearization and small-disturbance verification; not the OpenFAST aeroelastic plant. |
| Fixed / scheduled pitch control | `WIND_PITCH_Phase3H_AntiWindup.m`, `WIND_PITCH_Phase4B_GainScheduledPI_Auto_01.slx`, `WIND_PITCH_Phase4G_TransitionCheck.m` | PI and anti-windup development. The later ROSCO source modification is a distinct implementation. |
| Actuator envelope | `WIND_PITCH_Phase5A_ActuatorEnvelope.m`, `WIND_PITCH_Phase5A_Results.csv`, `WIND_PITCH_Phase5B_Feasibility.csv` | 144 step cases and 36 configurations; none passed the complete provisional four-scenario screen. |
| Generator fidelity and verification | `WIND_PITCH_ResearchPlant_RevC_Generator_02.slx`, `WIND_PITCH_Phase5B3F_LimiterUnitTest.m`, `WIND_PITCH_Phase5B3G_NegativeSlew.m`, `WIND_PITCH_Phase5C2_Results.csv` | Torque magnitude/slew, power accounting and deterministic rate sensitivity under the revised generator model. |
| Implemented controller source | `controller/WIND_PITCH_AW_Lead_T0p4.patch`, `controller/configs/R4_DISCON.IN`, `controller/configs/AW_Lead_DISCON.IN`, `controller/build_provenance.json` | Audit of the source change and frozen simulated controller settings. No independent clean-source rebuild completed. |
| Paired turbulent response | `data/15mps_SixSeed_Cases.csv`, `data/18mps_SixSeed_Cases.csv`, `data/TradeoffMatrix.csv` | Principal quantitative comparison. Six matched 600-second realizations per wind speed. |
| Precision and operating envelope | `data/PitchRatePrecision.csv`, `data/OperatingEnvelope.csv`, `data/TowerVariance.csv` | Compressed-output derivative audit; 13/18/22 m/s pilots; low-frequency tower-moment diagnosis. Single-seed 13 and 22 m/s conditions are exploratory only. |

## Differences to preserve in any report

1. **Wind input:** Simulink actuator studies primarily use deterministic steps; OpenFAST validation uses full-field turbulent wind realizations. Match the interpretation to the actual disturbance.
2. **Controller:** Fixed and scheduled PI with anti-windup in Simulink are not identical software implementations to the modified ROSCO controller. Do not equate tuning constants directly.
3. **Generator:** The Simulink Rev B/Rev C model comparison investigates generator-control fidelity, but does not independently validate the OpenFAST generator implementation.
4. **Structural loads:** The reduced-order Simulink study cannot produce the aeroelastic tower-base and blade-root DEL metrics reported from OpenFAST.
5. **Acceptability:** The project's 5% peak overspeed target is provisional, not a certified turbine limit. No Phase 5B configuration passed all provisional step scenarios, and the final candidate is not demonstrated to satisfy every absolute screen.
6. **Reproducibility:** Recovered MATLAB `.slx` files can be inspected as archives but have **not** been rerun in MATLAB after recovery. The publication draft omits the original complete OpenFAST model input deck, wind-field binaries and large output files, so complete simulation reproduction is not yet a one-command workflow.

## Source-file integrity

The publication model set has 112 selected files, including 39 MATLAB `.m` scripts, 16 Simulink `.slx` models, 29 `.mat` files, 27 CSVs and one reference text file. This selection preserves the original 143-file backup separately. File contents were preserved by checksum during copying in Phase 8F. The archive scan is a file-integrity check, not a numerical execution test.
