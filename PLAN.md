# Slosh-Aware Propellant Transfer Twin

This repository contains a planar research twin of two docked vehicles with cryogenic slosh, a docking spring-damper, and a learning game over a representative propellant-transfer sequence.

## Built system

- C++ core: Dodge pendulum parameters, Mikishev damping, coupled docked dynamics, PD and slosh-aware MPC, process models for the learning stages.
- Python bindings and a CLI that accept JSON requests.
- Seeded Monte Carlo and validation scripts.
- React, Three.js, and WebAssembly demo with 17 staged challenges.

## Limits

The twin is not flight-qualified. Several vehicle numbers, loads, and process rates are representative assumptions and are labeled that way in the game and docs.

## Checks

Native build, GoogleTest, scenario verification, difficulty sweep, and the frontend tests are the regression gates. See `docs/EVALUATION.md` for measured results.
