# WIND-PITCH | Actuator-Constrained Wind-Turbine Pitch Control

**Independent engineering research | NREL 5-MW reference turbine | MATLAB/Simulink, OpenFAST 5.0.0, TurbSim, ROSCO v2.10.6**

> **Engineering disposition:** The modified controller is retained as a research candidate, **not approved for turbine deployment**. Improved rotor-speed regulation came with higher pitch-actuator duty and, at 18 m/s, increased tower-base short-term fatigue-equivalent loading.

## Engineering question

**How much collective-pitch actuator capability is needed to regulate rotor speed above rated, and how far can controller improvements compensate for constrained pitch response?**

This project investigates the trade-off between rotor-speed regulation, commanded pitch activity and structural loading. It combines reduced-order MATLAB/Simulink actuator studies with full-turbine OpenFAST/ROSCO comparisons. The two modeling levels answer different questions and are not treated as numerically interchangeable.

## Principal results

**Reference comparison:** retuned conventional ROSCO R4 versus modified ROSCO with rate-aware anti-windup and a 0.4 s acceleration-lead term.

- Turbine: NREL 5-MW reference; first-order pitch-actuator lag: **0.30 s**; pitch-rate constraint: **+/-2 deg/s**.
- Inflow: IEC Kaimal NTM-B; **six matched wind seeds at 15 m/s and six at 18 m/s**, using the same turbulent wind realizations for each controller.
- Evaluation: **600 s per realization**. Changes below are calculated from the ratio of six-seed mean metrics (modified relative to R4).

| Metric (modified vs R4) | 15 m/s | 18 m/s |
|---|---:|---:|
| Rotor-speed RMS error | **-22.55%** | **-26.21%** |
| Peak overspeed (mean of seedwise peaks) | -23.41% | -22.05% |
| Generator-power standard deviation | -2.24% | -16.35% |
| Collective-pitch travel | **+15.88%** | **+37.00%** |
| RMS collective-pitch rate | +7.60% | +32.66% |
| Blade-root moment DEL, m = 10 | +0.02% | +1.71% |
| Tower-base moment DEL, m = 4 | -2.49% (inconclusive) | **+9.30%** |

At both wind speeds, speed-error reductions appeared in all six paired seeds, while pitch travel increased in all six. At 18 m/s the tower DEL increase also appeared in all six seeds; the descriptive paired-bootstrap 95% interval was **+5.7% to +13.4%**. The 15 m/s tower DEL interval crossed zero. These six-seed, short-term comparisons are not lifetime fatigue or IEC design-load evidence.

**Important absolute-performance caveat:** the modified controller's six-seed mean peak overspeed was approximately **6.06% at 15 m/s** and **7.09% at 18 m/s**. Both exceeded the study's *provisional*, non-certified 5% overspeed screening target despite improving over R4.

## Paired-seed evidence

![Rotor-speed RMS by matched turbulent wind seed](figures/SpeedRMS_by_seed.png)

![Collective-pitch travel by matched turbulent wind seed](figures/PitchTravel_by_seed.png)

![Tower-base short-term damage-equivalent load by matched turbulent wind seed](figures/TowerDEL_by_seed.png)

The plotted results are supported by [six-seed numerical tables](data/15mps_SixSeed_Cases.csv), the [18 m/s table](data/18mps_SixSeed_Cases.csv), and the [trade-off matrix with descriptive bootstrap intervals](data/TradeoffMatrix.csv).

## Investigation and design decisions

1. **Reduced-order model:** nonlinear rotor/aerodynamic dynamics, local linearization, generator and pitch-actuator dynamics, fixed/scheduled PI, and rate-limited deterministic wind-step tests in MATLAB/Simulink.
2. **Actuator envelope:** 144 step cases spanning four disturbances, two controller families, three lags and six rate limits. None of the 36 grouped controller/lag/rate configurations passed all four provisional scenarios.
3. **Full-turbine comparison:** retuned ROSCO R4 used as the relevant control baseline. A research-only source patch introduces rate-aware anti-windup and acceleration lead; six matched seeds per primary mean wind speed support the comparative assessment.
4. **Engineering audit:** independently checked patch reconstruction, pitch-rate output precision, relative load metrics, low-frequency tower response and limits of evidence.

**Design decision:** retain the modified controller as a speed-regulation research demonstration, **not** as a generally superior or deployment-ready controller. The results motivate future load-aware control and explicit actuator-duty constraints; those extensions are not necessary to close this study.

## Find the engineering evidence

| Location | Contents |
|---|---|
| [Final engineering disposition](docs/Final_Engineering_Disposition.md) | Decision, study assumptions, absolute screens, trade-offs, uncertainty and unresolved qualification requirements |
| [Engineering review](docs/EngineeringReview.md) | Six-seed metrics, paired intervals, precision checks and negative findings |
| [Model-fidelity traceability](docs/Model_Fidelity_Traceability.md) | Separates MATLAB/Simulink sensitivity models from ROSCO/OpenFAST aeroelastic evidence |
| [Publication readiness](docs/Publication_Readiness.md) | Verified elements and outstanding reproducibility/licensing checks |
| [MATLAB/Simulink artifacts](models/matlab_recovered/) | **112 checksummed files:** 39 MATLAB scripts, 16 Simulink models, 29 MAT files, 27 CSVs, one aerodynamic reference table |
| [MATLAB source manifest](audit/MATLAB_Source_Manifest.csv) | File sizes and SHA-256 checksums for the 112 original selected files |
| [Controller patch](controller/WIND_PITCH_AW_Lead_T0p4.patch) and [provenance](controller/build_provenance.json) | Research code change from ROSCO v2.10.6 and recorded source/binary hashes |
| [Controller configurations](controller/configs/) | Frozen R4 and modified-controller DISCON configurations |
| [Wind inputs](wind_inputs/) and [results tables](data/) | Representative TurbSim settings and selected comparative outputs |

## Reproducibility boundary

The curated source package preserves selected original MATLAB/Simulink files byte-for-byte, with **112/112 manifest hashes checked at release staging**. This verifies file integrity, **not** functional reproducibility.

- The recovered `.slx` models were structurally inspected but **not rerun in MATLAB after recovery**.
- The controller patch was checked to reconstruct its intended ROSCO source modification, but a **clean independent source-to-binary rebuild remains unverified**.
- Complete OpenFAST input decks, full turbulent wind-field files and large binary output series are **not included**. This is not a one-command replication package.
- Short-term DEL cannot establish service-life fatigue; six seeds and pilot 13/22 m/s cases cannot certify a full wind-speed envelope or shutdown response.
- Actuator electrical power, temperature, wear, structural reliability and hardware validation remain open.

## Software, data provenance and licensing

For provenance and reuse terms, see [Rights and Attribution](RIGHTS_AND_ATTRIBUTION.md).

- **[ROSCO](https://github.com/NatLabRockies/ROSCO), v2.10.6**: the modified controller is based on upstream open-source ROSCO; its Apache License 2.0 is retained in [third_party/ROSCO_LICENSE.txt](third_party/ROSCO_LICENSE.txt). The controller patch is **not** an upstream ROSCO release.
- **[OpenFAST](https://github.com/OpenFAST/openfast)** and TurbSim: simulation tools referenced by this study, not redistributed here as software packages.
- **NREL 5-MW reference turbine:** reference model underlying both study levels. The included rotor-performance text was compared byte-for-byte with the same file in the official ROSCO repository; details and upstream attribution are documented in [Rights and Attribution](RIGHTS_AND_ATTRIBUTION.md).
- No separate open-source license is granted for independently authored WIND-PITCH code or documents. Original material remains under its respective copyright and other applicable rights; upstream ROSCO components retain their own license terms.

**Research-only release.** The results do not constitute an OEM controller assessment, certification, design-load campaign, or approval for field use.

---
**Evidence cut-off:** 30 November 2026. **Status:** simulation research completed; engineering disposition documented; independent reproducibility and deployment qualification outstanding.
