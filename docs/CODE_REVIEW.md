# Code review

Review date: 2026-12-26, with a follow-up on 2026-12-28. Scope: the implementation on this branch.

## 2026-12-28 follow-up

- Mikishev finite-depth damping now follows Yang and West, AIAA 2012-4294, Eq. (3), with unit checks at h/R = 0.3, 0.6, 1.0, and 2.0.
- MPC keeps the affine operating-point term, uses a shorter prediction step, and adds a pitch-integral trim. On the checked disturbance case it beat PD on pitch RMS, slosh RMS, and effort, with zero fallbacks.
- Dock loads are computed in the dock frame. The dock releases at undock. JSON requests use a real parser.
- Stage 15 now requires clearance after release, so a zero separation force fails for the manual default.
- Remaining gaps: several process stages are still lumped models, Stage 15 MPC lateral load was higher than PD in the separation probe, and the 3D scene is improved but still a simplified vehicle model.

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
