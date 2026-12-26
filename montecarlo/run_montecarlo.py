#!/usr/bin/env python3
"""Seeded Monte Carlo comparison of PD and slosh-aware MPC.

Dispersions are labeled assumptions, not flight measurements.
"""

from __future__ import annotations

import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))

import slosh_py  # noqa: E402


def percentile(values: list[float], p: float) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(math.ceil(p / 100.0 * len(ordered)) - 1)))
    return ordered[idx]


def one_case(rng: random.Random, controller: str, seed: int) -> dict:
    stack = slosh_py.representative_orbital_stack()
    stack.vehicle1.tank.fill_fraction = rng.uniform(0.45, 0.75)
    stack.vehicle2.tank.fill_fraction = rng.uniform(0.20, 0.40)
    stack.damping_override = rng.uniform(0.005, 0.03)
    state = list(slosh_py.default_initial_state(stack))
    state[2] = rng.uniform(-0.02, 0.02)
    state[6] = state[2]
    state[3] = rng.uniform(-0.05, 0.05)
    req = slosh_py.SimRequest()
    req.stack = stack
    req.initial_state = state
    req.duration_s = 6.0
    req.dt_s = 0.005
    req.output_dt_s = 0.05
    req.controller = controller
    req.seed = seed
    thrust = rng.uniform(1800.0, 3200.0)
    req.manual.axial_force_1_n = thrust
    req.manual.axial_force_2_n = thrust
    req.disturbance_torque_nm = rng.uniform(6000.0, 14000.0)
    req.disturbance_start_s = 0.4
    req.disturbance_duration_s = 0.25
    result = slosh_py.run_simulation(req)
    return {
        "controller": controller,
        "rms_pitch_rad": result["rms_pitch_rad"],
        "peak_abs_pitch_rad": result["peak_abs_pitch_rad"],
        "peak_lateral_load_n": result["peak_lateral_load_n"],
        "peak_abs_slosh_rad": result["peak_abs_slosh_rad"],
        "control_effort_nms": result["control_effort_nms"],
        "mpc_fallback_count": result["mpc_fallback_count"],
        "any_invalid_regime": result["any_invalid_regime"],
    }


def summarize(rows: list[dict], key: str) -> dict:
    values = [row[key] for row in rows]
    return {
        "n": len(values),
        "p50": percentile(values, 50),
        "p90": percentile(values, 90),
        "mean": sum(values) / len(values),
    }


def main() -> int:
    n = 12
    seed = 20261226
    report = {
        "seed": seed,
        "n_per_controller": n,
        "parameter_class": "representative_assumption",
        "flight_qualified": False,
        "controllers": {},
    }
    for controller in ("pd", "mpc"):
        rng = random.Random(seed)
        rows = [one_case(rng, controller, seed) for _ in range(n)]
        report["controllers"][controller] = {
            "rms_pitch_rad": summarize(rows, "rms_pitch_rad"),
            "peak_lateral_load_n": summarize(rows, "peak_lateral_load_n"),
            "control_effort_nms": summarize(rows, "control_effort_nms"),
            "fallback_total": sum(row["mpc_fallback_count"] for row in rows),
            "cases": rows,
        }
    out = ROOT / "montecarlo" / "results.json"
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: v for k, v in report.items() if k != "controllers"}, indent=2))
    for name, block in report["controllers"].items():
        print(name, "rms_p50", block["rms_pitch_rad"]["p50"], "effort_p50", block["control_effort_nms"]["p50"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
