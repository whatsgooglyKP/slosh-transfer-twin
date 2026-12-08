# slosh-transfer-twin

**Slosh-Aware Propellant-Transfer / Docking Dynamics Twin** — a fast, validated reduced-order dynamics simulator of a docked two-vehicle stack whose liquid propellant is represented by equivalent mechanical (pendulum) slosh elements, with a slosh-aware MPC and Monte Carlo studies, plus an interactive 3D web demo.

Private portfolio project of Kevin Pinard (flagship for SpaceX / NASA hiring: C++ numerics, physics, MPC, Monte Carlo, simulation).

## Status
- 2026-12-07: Planning only. See [PLAN.md](PLAN.md). No code yet.

## Why
- SpaceX ship-to-ship cryogenic propellant-transfer demo targeted for Q1 2027.
- NASA 2024 Civil Space Shortfalls #21 (in-space/on-surface transfer of cryogenic fluids) and #39 (prediction modeling of cryogenic fluid dynamics).

## Planned architecture
- `core/` C++ dynamics (rigid bodies + pendulum slosh modes, docking interface, integrators)
- `bindings/` pybind11 Python API
- `control/` baseline PD vs linear slosh-aware MPC (QP)
- `montecarlo/` dispersion studies
- `validation/` Dodge/EUCASS parameters, Basilisk cross-check, NASA published figures
- `viz/` React + Three.js demo (docked-stack animation, slosh overlay, load gauges)

## License
Unlicensed while private.
