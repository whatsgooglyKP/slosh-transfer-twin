# Architecture

The twin has four layers.

1. `core/` is the C++17 library. It owns Dodge pendulum parameters, the planar two-vehicle dynamics, RK4 integration, PD and slosh-aware MPC, and the lumped process models.
2. `bindings/` exposes the dynamics core to Python through pybind11.
3. `wasm/` compiles the same C++ sources to WebAssembly for the browser game.
4. `viz/` is the React and Three.js client. It loads scenario data, runs the WASM module, overlays target and attempt traces, and unlocks the next stage only after tolerances are met.

The dynamics state is planar: each vehicle has lateral position, axial position, pitch, and one pendulum angle. The docking interface is a spring-damper. Propellant transfer updates fill and recomputes slosh parameters. Mass-flow momentum terms are neglected.

MPC linearizes a reduced attitude-and-slosh model and solves a bounded quadratic program. If the solve fails, the controller falls back to PD.

The model is not flight-qualified.
