# slosh-transfer-twin

Slosh-aware propellant-transfer twin and learning game.

Private portfolio project. **Not flight-qualified.** Independent educational simulation with representative parameters. Not SpaceX or NASA data or endorsement.

## What this is

A planar C++ simulation of two docked vehicles. Liquid is a Dodge pendulum plus a fixed mass. The vehicles are coupled by a spring-damper docking interface. A baseline PD controller is compared with a slosh-aware model-predictive controller.

The browser game asks the player to recreate each stage of an in-orbit transfer, change inputs, and retry until explicit tolerances are met. Stages 11 and 15 run the same C++ dynamics compiled to WebAssembly. The other stages use labeled lumped models. See [docs/COVERAGE.md](docs/COVERAGE.md).

## Build and test

```bash
sudo apt-get install -y cmake g++ libeigen3-dev libgtest-dev pybind11-dev \
  python3-pybind11 python3-numpy python3-scipy python3-matplotlib python3-pytest \
  emscripten clang-tidy cppcheck

cmake -S . -B build -DCMAKE_CXX_COMPILER=g++
cmake --build build -j
./build/slosh_tests
python3 -m pytest tests/python -q
python3 validation/run_validation.py
python3 montecarlo/run_montecarlo.py
python3 scripts/verify_scenarios.py

./scripts/build_wasm.sh
cd viz
npm install
npm test
npm run build
npm run dev
```

Open the local Vite URL printed by `npm run dev`.

Sanitizer build:

```bash
cmake -S . -B build-san -DCMAKE_CXX_COMPILER=g++ -DSLOSH_ENABLE_SANITIZERS=ON -DSLOSH_BUILD_PYTHON=OFF
cmake --build build-san -j
./build-san/slosh_tests
```

## Docker

```bash
docker build -t slosh-transfer-twin .
docker run --rm slosh-transfer-twin
```

The image builds the native core and runs the C++ tests. It does not publish anything.

## Limits

- Representative vehicle parameters, not a public Starship model.
- Pendulum slosh is flagged invalid for Bond number below 10.
- Basilisk was not run.
- Mass-flow momentum terms are neglected.
- Process stages other than the docked transfer and separation cases are lumped models.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) and [docs/EVALUATION.md](docs/EVALUATION.md).
