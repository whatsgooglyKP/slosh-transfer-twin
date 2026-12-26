# Code review

Review date: 2026-12-26. Scope: the MVP implementation on this branch.

## What holds up

- Pendulum length and frequency match the Dodge closed form and the EUCASS 2019-0841 quoted 1.98 Hz case within the stated tolerances.
- The ground-tank simulation oscillates near the analytical frequency after the bench support was added. An earlier free-fall version correctly showed almost no relative slosh, which is what the equivalence principle predicts.
- WASM and native free-slosh trajectories matched to the printed sample precision on the checked case.
- Invalid inputs throw. MPC has a PD fallback path.
- Scenario references pass and the starting defaults fail, checked by `scripts/verify_scenarios.py`.

## Issues found and fixed during this review

1. Ground validation initially let the tank free-fall, so the pendulum did not oscillate. Fixed by holding the bench against gravity.
2. The first dynamics used finite differences and was too slow for interactive use. Replaced with an analytical velocity-product bias.
3. MPC linearized with zero thrust, which removed orbital effective gravity. Fixed by linearizing about the settling command.
4. MPC weights were too small, so the controller barely moved. Retuned; Monte Carlo then showed lower median pitch RMS and higher effort than PD.
5. A JSON request could not change gravity, so the Bond-number drill could not enter the invalid regime. Added `gravity_mps2`.
6. Frontend unlock logic could open a later stage from an out-of-order completion. Fixed so a stage unlocks only when every earlier stage is complete.
7. cppcheck reported shadowed names and an unused gauge variable. Those were renamed or removed.

## Remaining issues

- The JSON reader is a flat key scan, not a full parser. It is adequate for the game requests and rejects missing process stages, but it is not a general JSON library.
- clang-tidy reports floating-point loop counters in the process models. The loops use a fixed step and a bounded duration; they are acceptable for this MVP and should be converted to integer steps later.
- Docking, coupling, chilldown, and several other stages are lumped models, not the pendulum core.
- Docker is packaged, but Docker was not installed in the build environment, so the image was not built here.
- npm reported development-dependency advisories. `npm audit --omit=dev` reported 0 vulnerabilities.
- No browser end-to-end test clicks through every stage. Scenario solvability is checked natively, and frontend scoring/unlock tests cover the game rules.

## Verdict

The MVP is usable as a private educational twin. It is not a flight predictor.
