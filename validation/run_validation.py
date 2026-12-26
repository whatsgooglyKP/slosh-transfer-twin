#!/usr/bin/env python3
"""Run quantitative validation checks and write validation/results.json.

Every number written here is computed by this script or quoted from a cited
source. No agreement percentage is invented.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))
sys.path.insert(0, str(ROOT / "python"))

import slosh_py  # noqa: E402


def eucass_closed_form() -> dict:
    # Boisneau et al., EUCASS 2019-0841, R=0.115 m, h=0.15 m, g=9.81 m/s^2.
    radius = 0.115
    height = 0.15
    accel = 9.81
    freq = slosh_py.cylindrical_frequency_hz(radius, height, accel)
    xi = 1.841
    diameter = 2.0 * radius
    length = diameter / (2.0 * xi * math.tanh(2.0 * xi * height / diameter))
    omega = math.sqrt((accel / radius) * xi * math.tanh(xi * height / radius))
    freq_dispersion = omega / (2.0 * math.pi)
    return {
        "id": "V1_V2",
        "source": "Boisneau et al., EUCASS 2019-0841 Table 4; Dodge 2000 Table 3.2",
        "quoted_length_m": 0.064,
        "quoted_frequency_hz": 1.98,
        "computed_length_m": length,
        "computed_frequency_hz": freq,
        "dispersion_frequency_hz": freq_dispersion,
        "length_rel_error_vs_quote": abs(length - 0.064) / 0.064,
        "frequency_rel_error_vs_quote": abs(freq - 1.98) / 1.98,
        "frequency_match_dispersion": abs(freq - freq_dispersion) < 1e-12,
        "pass_length_1pct": abs(length - 0.064) / 0.064 <= 0.01,
        "pass_frequency_2pct": abs(freq - 1.98) / 1.98 <= 0.02,
        "note": (
            "EUCASS tank has a spherical cap; Dodge formulas are flat-bottom. "
            "Length and frequency do not depend on liquid mass. "
            "Quoted L1=6.4 cm and f1=1.98 Hz are the paper's Dodge values."
        ),
    }


def ground_frequency_from_sim() -> dict:
    stack = slosh_py.eucass_ground_tank()
    stack.damping_override = 0.0
    state = list(slosh_py.default_initial_state(stack))
    state[3] = 0.06
    req = slosh_py.SimRequest()
    req.stack = stack
    req.initial_state = state
    req.duration_s = 3.0
    req.dt_s = 0.002
    req.output_dt_s = 0.01
    req.controller = "manual"
    result = slosh_py.run_simulation(req)
    samples = result["samples"]
    crossings = []
    for prev, cur in zip(samples, samples[1:]):
        if prev["phi1_rad"] > 0.0 and cur["phi1_rad"] <= 0.0:
            crossings.append(cur["t_s"])
    freq = None
    if len(crossings) >= 2:
        freq = 1.0 / (crossings[1] - crossings[0])
    analytical = slosh_py.cylindrical_frequency_hz(0.115, 0.15, 9.81)
    return {
        "id": "V2_sim",
        "analytical_hz": analytical,
        "simulated_hz": freq,
        "crossings_s": crossings[:4],
        "rel_error": None if freq is None else abs(freq - analytical) / analytical,
        "pass_5pct": freq is not None and abs(freq - analytical) / analytical <= 0.05,
        "note": "Bench surrogate holds the tank against gravity. Coupled dock partner is heavy but not perfectly fixed.",
    }


def bond_labels() -> dict:
    water = slosh_py.fluid_by_id("water")
    # Bo = rho * a * R^2 / sigma. Solve a for Bo = 10 on the EUCASS radius.
    radius = 0.115
    a_bo10 = 10.0 * water.surface_tension_n_m / (water.density_kg_m3 * radius * radius)
    return {
        "id": "bond_thresholds",
        "nasa_bo_lt_10": "NTRS 20160008014: Bo<10 surface-tension dominated",
        "arxiv_bo_lesssim_1": "arXiv 2605.00168: spectrum shift once Bo ≲ 1",
        "water_eucass_radius_accel_for_bo_10": a_bo10,
        "regime_bo_0_4": slosh_py.bond_regime(0.4),
        "regime_bo_4": slosh_py.bond_regime(4.0),
        "regime_bo_25": slosh_py.bond_regime(25.0),
    }


def basilisk_status() -> dict:
    return {
        "id": "V3",
        "status": "not_run",
        "reason": "Basilisk was not installed or executed in this build environment. No trajectory agreement is claimed.",
    }


def qualitative_published() -> dict:
    return {
        "id": "V4_V5",
        "status": "not_digitized",
        "reason": (
            "TechPort 91476 / NTRS 20150018438 and SPHERES-Slosh figures were not digitized. "
            "No curve-fit agreement is claimed. SPHERES-Slosh raw data availability remains unverified."
        ),
    }


def main() -> int:
    report = {
        "flight_qualified": False,
        "checks": [
            eucass_closed_form(),
            ground_frequency_from_sim(),
            bond_labels(),
            basilisk_status(),
            qualitative_published(),
        ],
    }
    out = ROOT / "validation" / "results.json"
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    v1 = report["checks"][0]
    v2 = report["checks"][1]
    ok = bool(v1["pass_length_1pct"] and v1["pass_frequency_2pct"] and v2["pass_5pct"])
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
