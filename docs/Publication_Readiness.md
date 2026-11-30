# WIND-PITCH | Publication Readiness & Release Scope

**Review date:** 30 November 2026  
**Current visibility:** Private GitHub repository  
**Engineering decision:** Research candidate retained; **not approved for turbine deployment**

## Completed release checks

- [x] Local source inventory reconciled to **112 selected files**: 39 MATLAB scripts, 16 Simulink models, 29 MAT files, 27 CSVs, one reference text file.
- [x] Staged Git source contents matched the original manifest checksums: **112/112 SHA-256 verified**.
- [x] Full original 143-file source backup retained outside the public draft.
- [x] ZIP archive and Windows Zone.Identifier metadata excluded from initial Git commit.
- [x] Initial Git push to private `main` completed and local working tree reported clean.
- [x] Engineering disposition documents both positive and negative findings, including the 18 m/s structural-load penalty.
- [x] ROSCO source modification retained as a patch against v2.10.6, with source/binary hash provenance recorded.
- [x] Six matched turbulent seed comparisons at 15 and 18 m/s, selected data tables, and plots included.
- [x] Reproducibility limits and deployment restrictions prominently disclosed in README.

## Checks still open before public visibility

- [ ] **Private-information sweep:** inspect all 138 initially committed files (including source-code comments, text files, metadata and model containers) for identifying information, credentials, absolute paths and unintended third-party content. Prior local pattern screening is not a comprehensive secret scan.
- [ ] **Third-party data permission:** confirm source, attribution and redistribution terms for `models/matlab_recovered/Cp_Ct_Cq.NREL5MW.txt`. The file identifies itself as generated using the ROSCO toolbox. Do not equate that statement with a verified distribution license.
- [ ] **Project license:** make an explicit choice regarding independent author-created code and documentation, without implying the upstream ROSCO Apache 2.0 notice covers all files.
- [ ] **Manifest maintenance:** update any package-level README hash/size record following the presentation revision; the 112 original MATLAB/Simulink source hashes should remain untouched.
- [ ] **Public visibility:** change the repository from private only after the above issues have been resolved and the final GitHub view has been checked.

## Scientific and engineering qualification — explicitly unresolved

- [ ] A clean independent source-to-binary rebuild of the ROSCO modification has not been demonstrated.
- [ ] Recovered MATLAB/Simulink artifacts have not been re-executed after recovery.
- [ ] The public package omits complete OpenFAST model decks, raw turbulent wind-field files and large simulation outputs.
- [ ] Results are not a full IEC design-load campaign, lifetime fatigue assessment or validated cut-out/shutdown evaluation.
- [ ] Pitch-actuator electric power, motor torque, thermal duty, mechanical wear, reliability and experimental performance are unqualified.

These qualification gaps are **documented limitations**, not grounds to discard the completed comparative simulation study. They must not be presented as completed certification work.

## Release interpretation

The study demonstrates a meaningful **control-performance versus actuator-duty and structural-load trade-off**, not an unqualified controller improvement. In the 15/18 m/s paired study the modified controller reduced rotor-speed RMS error versus the retuned R4 baseline. It also raised pitch travel at both conditions and tower-base short-term DEL at 18 m/s. The provisional 5% mean peak-overspeed screen was not met.

**Disposition:** the simulation research may be described as completed; public portfolio release remains **pending the publication checks above**. No additional simulations are required to make the existing engineering finding publishable with honest boundaries.
