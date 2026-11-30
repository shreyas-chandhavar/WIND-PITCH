# WIND-PITCH | Final Publication Readiness Checklist

## Already completed
- [x] Copy of complete 143-file MATLAB archive preserved outside the public draft.
- [x] 112 selected WIND-PITCH MATLAB/Simulink files copied with matching checksums.
- [x] ROSCO source modification isolated to `Controllers.f90` and a replayable patch checked against v2.10.6.
- [x] Conventional baseline and modified ROSCO binary hashes recorded.
- [x] Six matched turbulent seed datasets at 15 and 18 m/s and paired uncertainty summaries saved.
- [x] Output precision, short-term DEL metrics, model-fidelity boundaries and negative findings disclosed.
- [x] Upstream ROSCO Apache 2.0 license copied in the draft.

## Before public GitHub publication
- [ ] Inspect all files for private information, absolute account paths and unintended third-party content.
- [ ] Retain the **full original backup privately**; do not commit it to GitHub.
- [ ] Remove temporary cache files, compressed working backups, raw wind fields and binary result dumps from the Git history.
- [ ] Decide the license for the user-authored code and documentation; retain existing upstream license notices.
- [ ] Review attribution/licensing for the aerodynamic coefficient lookup text file and any third-party turbine parameters.
- [ ] Clearly mark MATLAB post-recovery numerical execution as unverified, unless it is actually rerun.
- [ ] Clearly mark clean ROSCO source-to-binary reconstruction as unverified, unless performed.
- [ ] State that the release is a research study rather than a complete OpenFAST input-deck reproduction.
- [ ] Confirm intended GitHub visibility and push only after reviewing staged files.

## Future research, not a prerequisite for this project closure
- Broader seed counts / IEC design-load-case coverage and validated shutdown/cut-out behavior.
- Actuator motor power, torque, thermal loading, reliability and experimental tests.
- Load-aware redesign and a fresh independent comparison against a strong load-aware control baseline.

**Publication decision:** publish the evidence and source as a transparently bounded research portfolio; do not claim controller certification, hardware qualification, lifetime fatigue benefit or superiority to proprietary OEM controls.
