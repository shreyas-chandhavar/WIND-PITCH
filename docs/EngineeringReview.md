# WIND-PITCH | Phase 8A Engineering Review

## Frozen controller comparison

NREL 5-MW OpenFAST reference turbine.
Conventional ROSCO R4 versus modified ROSCO
with rate-aware anti-windup and a 0.4-s
acceleration lead. Actuator lag: 0.30 s.
Pitch-rate constraint: +/-2 deg/s.

IEC Kaimal NTM-B turbulence.
Six matched seeds at each reported wind speed.
Each evaluated simulation covers 600 seconds.

## Six-seed results

| Metric | 15 m/s | 18 m/s |
|---|---:|---:|
| Rotor-speed RMS error | -22.55% | -26.21% |
| Peak overspeed | -23.41% | -22.05% |
| Generator-power variability | -2.24% | -16.35% |
| Cumulative pitch travel | +15.88% | +37.00% |
| RMS pitch rate | +7.60% | +32.66% |
| Blade-root DEL, m=10 | +0.02% | +1.71% |
| Tower-base DEL, m=4 | -2.49% | +9.30% |

## Paired-bootstrap uncertainty

- 15 m/s, Rotor-speed RMS error: -22.55%; descriptive 95% bootstrap interval [-25.8%, -19.6%]; AW lower in 6/6 seeds.
- 15 m/s, Cumulative pitch travel: +15.88%; descriptive 95% bootstrap interval [+12.7%, +18.3%]; AW lower in 0/6 seeds.
- 15 m/s, Tower-base DEL, m=4: -2.49%; descriptive 95% bootstrap interval [-5.8%, +1.3%]; AW lower in 4/6 seeds.
- 18 m/s, Rotor-speed RMS error: -26.21%; descriptive 95% bootstrap interval [-28.9%, -23.0%]; AW lower in 6/6 seeds.
- 18 m/s, Cumulative pitch travel: +37.00%; descriptive 95% bootstrap interval [+33.4%, +40.8%]; AW lower in 0/6 seeds.
- 18 m/s, Tower-base DEL, m=4: +9.30%; descriptive 95% bootstrap interval [+5.7%, +13.4%]; AW lower in 0/6 seeds.

## Verification and limitations

- High-precision pitch-rate check: 2.000122 deg/s maximum for the two originally flagged cases.
- The 18 m/s six-seed series passed its
  high-precision pitch-rate screens.
- Short-term rainflow DEL is not lifetime damage.
- Six seeds do not establish design-load
  or certification-level statistical confidence.
- The 13 and 22 m/s cases are one-seed pilots.
- Some high-wind cases exceed the nominal
  25 m/s cut-out reference wind speed;
  shutdown logic has not been validated.
- Actuator electrical power, thermal loading,
  wear, and hardware reliability remain unverified.
- The modified controller has not been
  qualified for field deployment.

## Engineering disposition

Retain AW + Lead as a research candidate
demonstrating improved rotor-speed regulation.

Do not approve it as a full-envelope replacement.
The 18 m/s results show repeatable increases
in tower short-term DEL and pitch-actuator duty.

Further work should prioritize load-aware
control and actuator-duty constraints.
No fatigue-life benefit is claimed.
