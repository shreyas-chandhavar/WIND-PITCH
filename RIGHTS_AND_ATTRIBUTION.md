# WIND-PITCH | Rights, Provenance and Attribution

**Independent research portfolio.** This repository combines original project material with clearly identified external research software and a recovered upstream aerodynamic reference table.

## Original WIND-PITCH material

The independent engineering narratives, original MATLAB scripts, project-authored analysis, plots and original controller changes are attributed to the project author (GitHub: [@shreyas-chandhavar](https://github.com/shreyas-chandhavar)), to the extent they are original works.

**No repository-wide open-source license is granted for those independent materials.** Until the author explicitly selects and publishes a license, copyright and other applicable rights remain with their respective owners. Public GitHub visibility is not, by itself, permission to copy, modify or redistribute original files beyond applicable law and GitHub's terms.

This conservative rights statement is intentional; it does not prevent reading the portfolio and does not attempt to revoke rights already conferred by applicable upstream open-source licenses.

## ROSCO-derived components

- **Upstream:** [NatLabRockies/ROSCO](https://github.com/NatLabRockies/ROSCO), version **2.10.6** used for the controller study.
- **Upstream license:** Apache License, Version 2.0. A copy is preserved at [third_party/ROSCO_LICENSE.txt](third_party/ROSCO_LICENSE.txt).
- **Research source change:** [controller/WIND_PITCH_AW_Lead_T0p4.patch](controller/WIND_PITCH_AW_Lead_T0p4.patch) documents modifications against upstream `rosco/controller/src/Controllers.f90`. Original upstream portions remain subject to the upstream license and notices; authorship of modifications does not remove those terms.
- **Controller settings:** [controller/configs/](controller/configs/) contains study-specific ROSCO DISCON inputs. The configurations are not endorsed by the upstream project.

### NREL 5-MW rotor-performance table

`models/matlab_recovered/Cp_Ct_Cq.NREL5MW.txt` was compared with the file at the following upstream location:

[ROSCO/Examples/Test_Cases/NREL-5MW/Cp_Ct_Cq.NREL5MW.txt](https://github.com/NatLabRockies/ROSCO/blob/main/Examples/Test_Cases/NREL-5MW/Cp_Ct_Cq.NREL5MW.txt)

**Verification on 30 November 2026:** the complete text contents were identical to the upstream file. Its header identifies it as generated with the ROSCO toolbox. This project does **not** claim to have generated the upstream table, originated the NREL 5-MW reference turbine, or independently validated the underlying aero data. The file is attributed to the upstream ROSCO distribution, with upstream license and notices preserved. This verification is provenance evidence, not a separate legal opinion on all underlying turbine data rights.

## Other upstream software

**OpenFAST**, **TurbSim**, and **MATLAB/Simulink** are identified as software used in the research process. Their software distributions are not bundled in this repository. Their respective owners retain their rights; the project does not claim affiliation with or approval from MathWorks, the OpenFAST maintainers, ROSCO developers, NREL, or any turbine manufacturer.

## Scientific-use boundary

The study is a simulation-based research investigation. It does not certify turbine safety, provide a deployment-ready pitch controller, establish lifetime fatigue benefit, or supply a full reproduction of the OpenFAST simulation environment. See [Final Engineering Disposition](docs/Final_Engineering_Disposition.md).

**If the author later wishes to enable community reuse, a distinct licensing decision for eligible original materials should be made explicitly, without overriding upstream licenses.**
