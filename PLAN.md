# Slosh-Aware Propellant-Transfer / Docking Dynamics Twin — Build Plan
Owner: Kevin Pinard · Status: PLAN ONLY (nothing built yet) · Written Mon 2026-12-07 (America/New_York)
Repo: `slosh-transfer-twin` (private). Selected from `new-ideas-2026-12-07.md` idea #1 (combined 8.3).

## 1. Problem statement
**SpaceX side.** Starship's lunar architecture depends on moving cryogenic propellant between two ships in orbit. SpaceX's first ship-to-ship propellant-transfer demonstration is "planned for the first quarter of 2027" (https://starshipdesk.com/payloads/ ; https://en.wikipedia.org/wiki/List_of_Starship_launches). As of late 2026, "No very cold propellant has ever been moved from one spacecraft to another" (https://xlightmagazine.com/problems/propellant-transfer-in-orbit/). A docked stack carrying hundreds of tonnes of liquid that can move relative to the structure is a coupled fluid–structure–control problem: settling/ullage thrust, attitude control and docking-interface loads all interact with slosh.
**NASA side.** NASA 2024 Civil Space Shortfall Ranking (https://www.nasa.gov/wp-content/uploads/2024/07/shortfall-ranking-results-july-2024-508-tagged.pdf):
- #21 — 792: "In-space and On-surface Transfer of Cryogenic Fluids" (Cryogenic Fluid Management)
- #39 — 1194: "Prediction Modeling of Cryogenic Fluid Dynamics and Operations" (Cryogenic Fluid Management)
- #17 — 879: long-duration storage of cryogenic propellant (context)
**What we build.** A fast, validated reduced-order dynamics twin of a docked two-vehicle stack in which each vehicle's liquid is represented by equivalent mechanical slosh elements. It answers: how do slosh mass fraction, fill level, effective gravity (settling acceleration), and damping change (a) attitude/pointing stability, (b) docking-interface loads, and (c) control effort — and can a slosh-aware MPC beat a rigid-body-tuned controller? Output: C++ core, Python bindings, Monte Carlo harness, interactive 3D web demo, arXiv-style write-up, demo video.

## 2. Modeling foundations (real sources)
1. **Equivalent mechanical models (pendulum / spring-mass).** NASA SP-106, Abramson (ed.), *The Dynamic Behavior of Liquids in Moving Containers* (1966): https://ntrs.nasa.gov/search.jsp?R=19670006555 ; Dodge (SwRI, 2000) update: http://www.vibrationdata.com/tutorials/SwRI_SLOSH_Update.pdf. Dodge: "a pendulum represents the oscillation of the liquid c.m., while … a mass on a spring represents it … Both models give the same forces and torques, but the pendulum model has the advantage that its natural frequency (g/L)^0.5 varies with changes in the g acceleration exactly as does the sloshing frequency of the liquid. The spring-mass model has to change its spring constant K when there is a change in g." → **We use the pendulum form** because we sweep effective gravity (micro-g → settling thrust).
   Cylindrical flat-bottom closed-form parameters (Dodge 2000, as reproduced in EUCASS 2019-0841, https://www.eucass.eu/doi/EUCASS2019-0841.pdf): pendulum length L_n = d / (2 ξ_n tanh(2 ξ_n h/d)); slosh mass m_n = m_T [ d tanh(2 ξ_n h/d) / (ξ_n (ξ_n² − 1) h) ] (ξ_n = roots of J₁′); plus a rigidly attached mass m0 and pendulum-position offsets. Implementation must be checked against the EUCASS tabulated values (first mode ≈1.98 Hz in their bench case) before trusting.
2. **Low-g / Bond-number regimes.** Bo = ρ g R² / σ. NASA (Marshall/SLS) lattice-Boltzmann slosh page: "At very low Bond numbers (Bo<10), the hydrodynamics are dominated by the surface tension … Liquid-free surface interfaces become characteristically curved … The dominant time scale of the liquid dynamics increases into the tens or hundreds of seconds." https://ntrs.nasa.gov/api/citations/20160008014/downloads/20160008014.pdf . arXiv 2605.00168 (Apr 2026) shows curvature shifts the low-order slosh spectrum "once Bo ≲ 1": https://arxiv.org/abs/2605.00168 . **Plan:** pendulum ω = sqrt(a_eff/L) is gravity-driven; below Bo≈10 it is invalid → add an explicit "capillary regime" flag and (later) a capillary-corrected frequency as a sensitivity case, and report results per regime.
3. **Coupled vehicle–slosh dynamics during docking.** NASA Langley preprint AAS 25-173, "Implementation of a Slosh Mechanical Model During Spacecraft Approach and Docking": slosh as a free-moving particle in a constraint surface + inert particle, parameters tuned with CFD, integrated into approach/docking simulations; authors note Monte Carlo with high-fidelity multibody was intractable. https://ntrs.nasa.gov/api/citations/20250000811/downloads/AAS-25-173.pdf . Companion: "Docking Loads Due to Low-Gravity Propellant Motion" (NTRS 20250004056) https://ntrs.nasa.gov/citations/20250004056 (not read in full; use for docking-load framing).
4. **Slosh-aware control.** arXiv 2611.37303 (Nov 27 2026) "Sloshing Aware Tube MPC with Partial Tightening for Spacecraft Proximity Operations": a tube MPC whose constraint tightening is sized from the propellant slosh reaction; reports settled attitude error −12.8% vs nominal/tube MPC and 300/300 dockings vs 289/300 for nominal MPC. https://arxiv.org/abs/2611.37303 . We replicate the *idea* (slosh-state-augmented linear MPC, slosh-sized tightening) on our simpler model — comparison is qualitative, not a reproduction claim.
5. **Reference simulators / validation data.**
   - Basilisk (AVS Lab, ISC license): C++ modules `sphericalPendulum`, `linearSpringMassDamper`, `fuelTank` with mass depletion → independent cross-check of our coupled dynamics. https://avslab.github.io/basilisk/Documentation/simulation/dynamics/sphericalPendulum/sphericalPendulum.html ; https://github.com/AVSLab/basilisk
   - SPHERES-Slosh on ISS (KSC/FIT): long-duration microgravity slosh data (water, pill-shaped tank), CFD comparison; LESSON from the 2015 presentation: SPHERES thruster accelerations "are too low to create significant, dominating fluid motion"; crew pushing gave better data. https://ntrs.nasa.gov/api/citations/20150023503/downloads/20150023503.pdf ; https://ntrs.nasa.gov/api/citations/20170006556/downloads/20170006556.pdf . Raw dataset availability [UNVERIFIED]; use published figures/qualitative results only unless data is found.
   - NASA TechPort 91476 (FIT/KSC, water & LN2, ~30 cm spherical tank; damping, frequencies, forces vs CFD & analytical; "Good agreement"): https://techport.nasa.gov/projects/91476 ; https://ntrs.nasa.gov/api/citations/20150018438/downloads/20150018438.pdf . Ground-g validation target.
   - ISS Capillary Flow Experiments (capillary regime context): https://www.nasa.gov/wp-content/uploads/2025/07/capillary-flow-experiment.pdf
6. **Tools.** C++17/20 core + Eigen (linear algebra); integrators: fixed-step RK4 and adaptive RK45 (Boost.odeint or own) with energy/momentum conservation checks; pybind11 bindings; MPC: OSQP or qpOASES (QP solver) with CasADi for prototyping in Python; visualization: React + Three.js (Kevin's strength), logs as JSON/MCAP; MuJoCo optional (pendulum bodies) — not the core.

## 3. Key modeling approach
- **States:** docked-stack rigid body (planar 3-DOF first: x, z, pitch; then 6-DOF), each tank: 1–3 pendulum slosh modes per lateral axis (+ spherical pendulum later), fill fraction → slosh mass/length (Dodge formulas, time-varying as propellant moves between tanks).
- **Coupling:** Lagrange multibody / Newton–Euler with moving-mass terms (ṁ terms for transfer), slosh damping ζ from published correlations/experiments; docking interface modeled as stiff spring-damper (6 springs) between the two vehicles — interface loads = gauge output.
- **Effective gravity:** applied acceleration a_eff along axis (settling/ullage thrust or residual drag); ω_slosh = sqrt(a_eff/L_n). Bond number computed from a_eff, R, fluid properties (CoolProp: LOX, LCH4, LN2) to label regime.
- **Control:** baseline PD/PID attitude control tuned on the rigid model; slosh-aware linear MPC (state augmented with slosh angle/rate) via QP; compare pointing error, settling, propellant/actuator effort, docking-load peaks.
- **Monte Carlo:** dispersions on fill fraction, damping, slosh mass ratio, docking misalignment, thrust level; report distributions (percentiles) of peak interface loads, pointing error, settling time.

## 4. Architecture
```
slosh-transfer-twin/
  core/            C++ library: params (Dodge formulas), multibody+pendulum dynamics, integrators, docking interface
  bindings/        pybind11 -> Python
  control/         baseline PD, linear MPC (QP), optional tube tightening
  montecarlo/      Python harness, scenario configs (YAML/JSON), stats + plots
  validation/      reference cases (Dodge/EUCASS params, Basilisk cross-check, TechPort/SPHERES figures)
  viz/             React + Three.js web demo: docked stack, slosh pendulum overlay, load gauges, time scrubber
  android/         OPTIONAL Pixel 10 console (Kotlin/Compose) that mirrors gauges via WebSocket [later]
  docs/            PLAN.md, write-up (LaTeX/Markdown -> arXiv-style PDF)
  tests/           GoogleTest (C++), pytest
```
Data flow: scenario config → C++ sim → time series (CSV/JSON) → Monte Carlo aggregation → viz (precomputed runs + live re-run via WASM/pybind later).

## 5. Validation plan
| # | Check | Reference | Pass criterion (provisional) |
|---|---|---|---|
| V1 | Pendulum params (L_n, m_n, position) vs closed form | Dodge 2000 / EUCASS 2019-0841 tables | match to ~1% on L and m |
| V2 | Free slosh frequency vs analytical ω² = (g/R) ξ tanh(ξ h/R) | Dodge/SP-106 | ≤1–2% |
| V3 | Coupled single-vehicle dynamics (energy/angular momentum conservation, damping decay) | Basilisk sphericalPendulum | trajectory agreement within integrator tolerance |
| V4 | 1-g ground slosh frequencies/forces/damping (spherical tank) | TechPort 91476 / NTRS 20150018438 figures | qualitative + order-of-magnitude; digitized curves if legible |
| V5 | Microgravity qualitative behavior | SPHERES-Slosh published results | correct trends only; label as qualitative |
| V6 | MPC vs baseline | arXiv 2611.37303 qualitative claims | improvement direction consistent; no numeric reproduction claim |
Every validation figure records source, page, and how values were read (digitized vs quoted). No fabricated "agreement %".

## 6. Milestones (weekly, solo; MVP now Mar 1, 2027 — shared hours with docking-gnc-sim)
Updated Mon 2026-12-14: the original W1–W10 plan (MVP Feb 15) assumed 10–15 h/week for this project alone. Kevin is adding a second project, so hours are split and the MVP moves to Mar 1. Original W1–W10 sequence is preserved inside the table below (S2 = old W2, etc.). W1 (Dec 8–14) is assumed done (unchecked until Kevin confirms).

### Combined calendar — slosh-transfer-twin (S) + docking-gnc-sim (D), Dec 15, 2026 → Mar 2027
Assumptions (stated, not known): total budget stays **~12 h/week (10–15 h)** and is now **split across both projects** (hours shown as S/D). Kevin's real weekly hours are still unknown; at 10 h/week add ~2 weeks to every MVP date. Holiday week assumed ~8 h. Slosh W1 (Dec 8–14) is assumed done (repo skeleton, CMake/GoogleTest/pybind11/CI, `params` + V1); if not, D1 reuses nothing and S2 slips a week. The slosh MVP moves from Feb 15 to **Mar 1** because it now shares hours. All dates are targets.

| Wk | Dates (2026–27) | Slosh twin (S) | Docking GNC (D) | Hrs S/D |
|---|---|---|---|---|
| 1 | Dec 15–21 | S2: planar rigid body + 1 pendulum, RK4, energy check | D1: repo skeleton copied from slosh (CMake/GTest/pybind11/CI); CW closed-form STM vs numerical integration test (V1) | 6/6 |
| 2 | Dec 22–28 (holiday) | S3 start: two vehicles + interface spring-damper | D2: two-impulse targeting, V-bar/R-bar hops vs analytic (V2) | 3/5 |
| 3 | Dec 29–Jan 4 | S3 finish: time-varying fill, Bond-number labels; S4 Basilisk cross-check (V3) | D3: glideslope guidance, KOS/ellipsoid/corridor geometry, hold-point state machine. **Fri Jan 1–Sun Jan 4: extract `gnc-sim-core`** (integrators, MC harness, CMake/CI, viewer-kit) | 7/5 |
| 4 | Jan 5–11 | S5a: PD control + numerical linearization | D4: 6-DOF truth (quaternion, thrusters w/ min-impulse bit, plume-keepout), attitude PD/LQR | 4/8 |
| 5 | Jan 12–18 | S5b: linear MPC (OSQP/qpOASES) | D5: sensor models (rel-GPS, lidar, camera bearing, dropouts) + EKF v1 | 4/8 |
| 6 | Jan 19–25 | S6: Monte Carlo via shared harness; regime sweeps | D6: NEES/NIS consistency tests; Basilisk/Orekit cross-check (V3/V4) | 4/8 |
| 7 | Jan 26–Feb 1 | S7: validation V4/V5 vs published figures (**slosh focus**) | D7: IDSS Table 3.3.1.1-2 contact checker + MC dispersions | 8/4 |
| 8 | Feb 2–8 | S8a: web demo scaffold on shared viewer-kit | D8: Monte Carlo capture envelope, abort/retreat logic, results tables (**docking focus**) | 4/8 |
| 9 | Feb 9–15 | S8b: web demo v1 (gauges, sliders) | D9: Three.js demo v1 (corridor, KOS, nav-error ellipsoid, verdict panel) | 6/6 |
| 10 | Feb 16–22 | S9: MVP freeze, results tables | D10: demo polish, replay JSON, split-screen nominal vs off-nominal | 4/8 |
| 11 | Feb 23–Mar 1 | S9/S10: demo video, arXiv-style write-up, Docker, **tag `v0.1-mvp` (Mar 1)** | D11: validation appendix | 8/4 |
| 12 | Mar 2–8 | buffer/fixes; optional Pixel console | D12: demo video storyboard + recording; write-up draft | 4/8 |
| 13 | Mar 9–15 | polish | D13: write-up, Docker, **tag `v0.1-mvp` (Mar 15)** | 4/8 |
| 14 | Mar 16–22 | Packaging week: READMEs, GIFs, resume bullets, decide what to make public (nothing is public now; no contact with anyone without Kevin's say-so) | | shared |
| 15 | Mar 23–29 | Stretch (only if on schedule): slosh-laden target disturbance in docking contact (joint showpiece); Mission C latency/hold model | | shared |

Watch items: SpaceX ship-to-ship propellant-transfer demo (Q1 2027; update slosh framing when public); DSpARC launch/webinar (Jan 2027; re-check Mission A/B/C scope); NASA IDSS IDD revisions.

### Slosh-only task detail (unchanged from original plan)
- [ ] **W1 · Dec 8–14, 2026** — Read Dodge 2000 ch. on equivalent mechanical models + AAS 25-173; derive/verify cylindrical pendulum formulas; set up repo skeleton, CMake, GoogleTest, pybind11, CI (GitHub Actions). Deliverable: `params` module + V1 test.
- [ ] **W2 · Dec 15–21** — Planar single-tank rigid body + 1 pendulum (Lagrangian or Newton–Euler); RK4 integrator; energy check. Python notebook to visualize. V2.
- [ ] **W3 · Dec 22–28** — Two docked vehicles + docking interface spring-damper; slosh in each tank; time-varying fill (transfer schedule); Bond-number regime labeling with CoolProp. (Holiday week: lighter.)
- [ ] **W4 · Dec 29–Jan 4, 2027** — Basilisk cross-check (V3); 6-DOF extension plan; write derivation notes for the write-up.
- [ ] **W5 · Jan 5–11** — Baseline PD attitude control; linearize coupled system (numerical Jacobian); linear MPC with OSQP/qpOASES; add slosh states to MPC.
- [ ] **W6 · Jan 12–18** — Monte Carlo harness (fill, damping, misalignment, a_eff); percentile plots; regime sensitivity (micro-g vs settling).
- [ ] **W7 · Jan 19–25** — Validation sweep V4/V5 against published figures; document gaps honestly.
- [ ] **W8 · Jan 26–Feb 1** — Web demo v1 (React + Three.js): animated docked stack, pendulum overlay, load/pointing gauges, sliders (fill, thrust, controller toggle).
- [ ] **W9 · Feb 2–8** — MVP freeze: results tables, demo video storyboard + recording (showmanship: split-screen baseline vs slosh-aware controller, live gauge spikes at docking contact). Optional Pixel 10 console prototype.
- [ ] **W10 · Feb 9–15** — arXiv-style write-up (6–10 pp), README polish, reproducibility (Docker), tag `v0.1-mvp`.
- [ ] **Watch:** SpaceX ship-to-ship transfer demo (Q1 2027) — update framing/figures when public; DSpARC launch/webinar (Jan 2027) — check Mission B scope.

(Original week labels W1–W10 above map to S1–S10 in the combined table; original dates are superseded by the table.)

## 7. Deliverables
1. Private repo `slosh-transfer-twin`: C++ core, bindings, control, MC harness, tests, CI.
2. Short arXiv-style write-up (problem, model, validation, MPC comparison, MC results, limitations).
3. Demo video (60–120 s) + interactive web demo.
4. Validation appendix with sources/pages.

## 8. Risks
1. **Fidelity ceiling of equivalent models.** Pendulum models are linear/small-amplitude; at very low Bo the free surface is curved and pendulum frequency is wrong (Bo<10 regime; arXiv 2605.00168). Mitigation: label regimes, restrict claims to gravity-driven lateral slosh, cite limitations, add capillary sensitivity case.
2. **Vehicle parameters unknown.** No public detailed Starship tank geometry/mass/control data — use clearly labeled representative/scaled parameters and sensitivity sweeps, not "Starship numbers".
3. **Validation data access.** SPHERES-Slosh raw data may not be downloadable [unverified]; digitized figures are imprecise. Mitigation: rely on closed-form + Basilisk for quantitative checks, published figures for qualitative.
4. **C++ depth / schedule.** Kevin is strong in Python/TS/React, learning C++: keep C++ core small (Eigen, no templates-heavy), prototype math in Python first, port hot loops.
5. **Scope creep** (6-DOF, spherical pendulum, thermodynamics, Pixel app). MVP = planar 3-DOF + 1–2 slosh modes + linear MPC + MC + web demo.
6. **Portfolio framing honesty.** Don't imply SpaceX/NASA endorsement or that the twin predicts flight results.

## 9. DSpARC Mission B tie-in (honest)
Mission B = "autonomous robotic fluid couplers and power connections using a digital twin." This project models **tank/stack-scale** liquid slosh and vehicle dynamics, not robotic connector mating, contact mechanics, or thermal chill-down (that was the earlier N6 idea). Honest link: both are about **cryogenic fluid-handling on the lunar/Mars surface and in orbit**, and both use a digital-twin approach; the twin's force/load gauges could inform allowable disturbance at a coupler interface, but only as context. Treat this as a **portfolio/hiring** flagship first; DSpARC reuse only if Mission B rules reveal a slosh/dynamics component (unpublished).

## 10. Open questions for Kevin
- Hours/week available through Feb? Weekly milestone assumes 10–15 h.
- Planar-first (recommended) vs 6-DOF from start.
- Pixel 10 console: include in MVP or defer (defer recommended).
