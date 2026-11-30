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

- [x] **Targeted private-information sweep:** inspected 90 readable files, 16 decompressed Simulink containers (340 archive entries), 29 decompressed MATLAB MAT containers, and 3 PNG files for credential patterns, personal email addresses and account paths. No credible matches identified. This is not a formal exhaustive secret audit or proof of absence.
- [x] **Third-party provenance/attribution:** the aerodynamic coefficient table was matched byte-for-byte to the file in upstream `NatLabRockies/ROSCO/Examples/Test_Cases/NREL-5MW/`; the ROSCO Apache-2.0 license is retained. The upstream reference is documented in [Rights and Attribution](../RIGHTS_AND_ATTRIBUTION.md). Attribution verification is not a legal opinion about underlying data rights.
- [x] **Conservative project rights status documented:** original independent materials are not offered under a separate open-source license; upstream license obligations remain preserved. A future permissive license would need the author's explicit decision. See [Rights and Attribution](../RIGHTS_AND_ATTRIBUTION.md).
- [x] **Manifest maintenance:** refreshed the package-level README hash/size record after the presentation revision; the 112 original MATLAB/Simulink source hashes were not modified.
- [ ] **Public visibility:** GitHub repository currently remains private. The connected integration does not expose a repository-visibility change. The repository owner must use GitHub's Settings > General > Danger Zone > Change repository visibility for publication. The previously exposed GitHub PAT must also be revoked through account settings; token status cannot be verified from this integration.

## Scientific and engineering qualification — explicitly unresolved

- [ ] A clean independent source-to-binary rebuild of the ROSCO modification has not been demonstrated.
- [ ] Recovered MATLAB/Simulink artifacts have not been re-executed after recovery.
- [ ] The public package omits complete OpenFAST model decks, raw turbulent wind-field files and large simulation outputs.
- [ ] Results are not a full IEC design-load campaign, lifetime fatigue assessment or validated cut-out/shutdown evaluation.
- [ ] Pitch-actuator electric power, motor torque, thermal duty, mechanical wear, reliability and experimental performance are unqualified.

These qualification gaps are **documented limitations**, not grounds to discard the completed comparative simulation study. They must not be presented as completed certification work.

## Release interpretation

The study demonstrates a meaningful **control-performance versus actuator-duty and structural-load trade-off**, not an unqualified controller improvement. In the 15/18 m/s paired study the modified controller reduced rotor-speed RMS error versus the retuned R4 baseline. It also raised pitch travel at both conditions and tower-base short-term DEL at 18 m/s. The provisional 5% mean peak-overspeed screen was not met.

**Disposition:** the simulation research is completed and its contents have been reviewed for portfolio use. The repository remains **private until the owner performs account-level credential revocation and the deliberate visibility change**. No additional simulations are required to publish the existing findings with the documented boundaries.
