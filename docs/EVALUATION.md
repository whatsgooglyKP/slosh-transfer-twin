# Evaluation

Not flight-qualified. Numbers below were produced by the commands in this repository on 2026-12-26.

## Validation

From `validation/results.json`:

- EUCASS / Dodge length: computed 0.06350 m versus quoted 0.064 m, relative error 0.78%. Pass at 1%.
- EUCASS / Dodge frequency: computed 1.97819 Hz versus quoted 1.98 Hz, relative error 0.091%. Pass at 2%.
- Dispersion formula and pendulum frequency agree to numerical precision.
- Simulated bench slosh frequency: 1.9608 Hz versus analytical 1.9782 Hz, relative error 0.88%. Pass at 5%.
- Bond labels: Bo 0.4 `invalid_capillary`, Bo 4 `marginal_low_bond`, Bo 25 `gravity_driven`.
- Basilisk cross-check: not run.
- TechPort and SPHERES-Slosh figures: not digitized. No agreement claim.

Water Bond number 10 on the EUCASS radius occurs near 0.0552 m/s^2, computed from the EUCASS water properties.

## Controller comparison

Seeded Monte Carlo, 12 cases per controller, seed 20261226, representative stack:

| Controller | RMS pitch p50 (rad) | RMS pitch p90 (rad) | Effort p50 (N m s) | Fallbacks |
| --- | --- | --- | --- | --- |
| PD | 0.003874 | 0.006010 | 11687 | 0 |
| MPC | 0.002328 | 0.003763 | 50916 | 0 |

The table above is the earlier Monte Carlo record. After the controller revision, a single disturbance case (8 s, initial pitch 0.03 rad, slosh 0.06 rad, 12 kN m torque pulse) measured:

| Controller | RMS pitch (rad) | RMS slosh | Effort (N m s) | Fallbacks |
| --- | --- | --- | --- | --- |
| PD | 0.00755 | 0.0552 | 22844 | 0 |
| MPC | 0.00678 | 0.0522 | 18969 | 0 |

That case is a regression check, not a replacement for a fresh Monte Carlo. The earlier table still shows MPC using more effort on that dispersion set.

Stage 15 separation probe, force 1800 N, undock at 1 s:

| Controller | Peak lateral load (N) | Final clearance (m) | Fallbacks |
| --- | --- | --- | --- |
| PD | 1.231 | 0.2261 | 0 |
| MPC | 0.699 | 0.3057 | 0 |

MPC peak lateral load is lower than PD on this separation case, and the C++ test `Control.MpcPassesStage15WithLowerLateralLoadThanPd` asserts that comparison.

## Difficulty sweep

`scripts/sweep_difficulty.py` recorded these pass fractions in `docs/sweep_results.json`:

| Stage | Pass fraction |
| --- | --- |
| 1 campaign | 1/8 |
| 2 boil-off | 2/8 |
| 3 rendezvous | 1/8 |
| 4 docking | 2/8 |
| 5 coupling | 1/8 |
| 6a settling | 1/5 |
| 6b PMD | 2/8 |
| 7 gauging | 1/5 |
| 8 pressure | 2/8 |
| 9 chill line | 2/8 |
| 10 CHV | 2/8 |
| 11 transfer | 1/8 |
| 12 receiver | 1/8 |
| 13 stop | 1/5 |
| 14 purge | 1/5 |
| 15 separation | 1/5 |
| 16 fault | 1/5 |

## Scenario checks

`scripts/verify_scenarios.py` reported all 17 stage simulations solvable by the stored reference and failing on the stored default inputs.

## Tests

- C++ GoogleTest: 15/15 passed.
- C++ GoogleTest under ASan/UBSan: 15/15 passed.
- Python bindings: 2/2 passed.
- Frontend Vitest: 4/4 passed.
- Frontend production build: succeeded.

## Checks that ran

| Check | Result |
| --- | --- |
| CMake release build with `-Wall -Wextra -Wpedantic -Wshadow -Werror` | passed |
| ASan/UBSan tests | passed |
| cppcheck warning/style | completed; remaining notes were addressed or are style-only |
| clang-tidy | ran; reported float-loop-counter warnings in process models |
| Validation script | passed quantitative V1/V2 checks |
| Monte Carlo | completed, seed 20261226 |
| Scenario verifier | 17/17 references pass, defaults fail |
| WASM vs native free-slosh sample | max absolute phi difference 0 on the checked case |
| Docker image build | not run; Docker was not installed |
| GitHub Actions | workflow added; not executed in this environment |

## Limitations

The twin uses representative masses and tank sizes. It neglects mass-flow momentum, thermodynamics in the dynamics core, and capillary free-surface shape. Low Bond number runs are labeled invalid for the pendulum model. Nothing here predicts a flight result.
