# Physics baseline scorecard

Reference checks for the slosh physics, meant as the "before" measurement for
later model improvements. Not flight-qualified.

## Current physics model

- Planar C++17 multibody model of two docked vehicles (8 generalized
  coordinates: lateral, axial and pitch for each vehicle, plus one pendulum
  angle per tank), integrated with RK4.
- Each tank's liquid is a Dodge (2000) first-mode pendulum plus a fixed mass,
  with cylindrical closed forms for pendulum length, slosh mass and hinge
  height. Only mode 1 is simulated.
- Pendulum damping is linear, with the ratio from the Mikishev & Dorozhkin
  smooth-wall correlation unless `damping_override >= 0`.
- The Bond number is computed and labeled (`invalid_capillary`,
  `marginal_low_bond`, `gravity_driven`), but surface tension does not enter
  the equations of motion.
- Propellant transfer is a quasi-steady fill update; mass-flow momentum terms
  are neglected (documented limitation).

## Run

```bash
cmake -S . -B build -DCMAKE_CXX_COMPILER=g++ && cmake --build build -j
python3 baseline/run_baseline.py      # writes baseline/BASELINE_SCORECARD.md and baseline/baseline_scorecard.json
python3 -m pytest baseline -q
```

## Checks

| ID | Reference |
|---|---|
| C1 | First-mode frequency vs fill: omega^2 = (g xi11 / R) tanh(xi11 h / R), xi11 = 1.84118 (Abramson, NASA SP-106; Dodge 2000). Bench tank, fixed by the bench support. |
| C2 | Free-decay damping ratio vs Mikishev & Dorozhkin (Yang & West, AIAA 2012-4294; Dodge 2000 Eq. 2.6b). |
| C3a | Settling-thrust slosh frequency in orbit vs the same dispersion relation at the sensed axial acceleration. |
| C3b | Bond regime labels vs Bo = rho a R^2 / sigma thresholds. |
| C3c | Capillary-dominated slosh at Bo << 1: NOT_MODELED (label only). |
| C4 | Total propellant mass conserved across a transfer. |
| C5a | Slosh-mass lateral offset \|L1 sin(phi)\| stays inside the tank radius. |
| C5b | Donor-tank slosh frequency follows the falling fill during a transfer. |
