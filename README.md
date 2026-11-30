# WIND-PITCH

## Actuator-Constrained Wind-Turbine Pitch Control

An independent engineering study using MATLAB/Simulink,
ROSCO v2.10.6, OpenFAST and TurbSim.

### Research question

How much pitch-actuator capability is needed to
regulate rotor speed above rated, and how far can
controller modifications compensate for limited
actuator response?

### Controller investigated

Modified ROSCO with rate-aware anti-windup and a
0.4-second acceleration-lead term.

Benchmark configuration:
- NREL 5-MW reference turbine
- Actuator lag: 0.30 s
- Pitch-rate limit: +/-2 degrees/s
- IEC Kaimal NTM-B turbulence
- Six matched wind seeds at 15 and 18 m/s

### Verified results versus retuned ROSCO R4

| Metric | 15 m/s | 18 m/s |
|---|---:|---:|
| Rotor-speed RMS error | -22.55% | -26.21% |
| Peak overspeed | -23.41% | -22.05% |
| Cumulative pitch travel | +15.88% | +37.00% |
| Tower-base DEL | -2.49% | +9.30% |

The 15 m/s tower-fatigue change is inconclusive.

At 18 m/s, increased tower DEL and pitch travel
were observed in all six matched realizations.

### Main conclusion

The proposed modification improves rotor-speed
regulation in the investigated actuator-constrained
benchmark but increases actuator duty and can
increase structural fatigue loading.

It is not validated as a full-envelope replacement
for an industrial wind-turbine controller.

### Repository contents

- `controller/`: source modification and provenance
- `data/`: selected numerical results
- `figures/`: paired-seed comparison plots
- `docs/`: engineering review
- `wind_inputs/`: representative TurbSim inputs
- `models/`: reserved for MATLAB/Simulink artifacts

Full wind fields and OpenFAST binary outputs are
not included because of their size.

### Software attribution

Controller changes are based on ROSCO v2.10.6:
https://github.com/NatLabRockies/ROSCO

ROSCO is licensed under Apache License 2.0.
The patch identifies the modification to upstream
`rosco/controller/src/Controllers.f90`.

OpenFAST and TurbSim are separate upstream
software dependencies.

### Current reproducibility limitations

The patch has been independently checked to
reconstruct the candidate source file.

A clean source-to-binary rebuild and the complete
MATLAB/Simulink artifact transfer remain to be
documented.

This is simulation-based research, not a turbine
certification or hardware qualification.

## Final engineering review

- [Final engineering disposition](docs/Final_Engineering_Disposition.md): method, six-seed results, provisional requirements, structural-load trade-off and acceptance decision.
- [Model-fidelity traceability](docs/Model_Fidelity_Traceability.md): how the MATLAB/Simulink sensitivity models relate to the modified ROSCO/OpenFAST comparison.
- [Publication readiness](docs/Publication_Readiness.md): what is verified and what remains unverified.

**Interpretation:** This repository represents an independent simulation research study. The modified ROSCO controller improved rotor-speed RMS error relative to the tested retuned R4 baseline, but increased pitch movement and, at 18 m/s, tower-base short-term fatigue-equivalent loading. It is not a validated industrial replacement controller.
