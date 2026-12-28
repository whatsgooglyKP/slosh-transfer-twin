#!/usr/bin/env python3
"""Coarse pass-window audit for the 17 learning stages."""

from __future__ import annotations

import json
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / "build" / "slosh_cli"


def run(request: dict) -> dict:
    raw = subprocess.check_output([str(CLI)], input=json.dumps(request).encode())
    return json.loads(raw)


def passes(result: dict, rule: dict) -> bool:
    if rule.get("flag") and not result.get("flag"):
        return False
    if "metric_a_max" in rule and result.get("metric_a", 1e99) > rule["metric_a_max"]:
        return False
    if "metric_a_min" in rule and result.get("metric_a", -1e99) < rule["metric_a_min"]:
        return False
    if "metric_c_min" in rule and result.get("metric_c", -1e99) < rule["metric_c_min"]:
        return False
    if "metric_b_max" in rule and result.get("metric_b", 1e99) > rule["metric_b_max"]:
        return False
    if "metric_c_max" in rule and result.get("metric_c", 1e99) > rule["metric_c_max"]:
        return False
    if "peak_slosh_max" in rule and result.get("peak_abs_slosh_rad", 1e99) > rule["peak_slosh_max"]:
        return False
    if "peak_slosh_min" in rule and result.get("peak_abs_slosh_rad", -1e99) < rule["peak_slosh_min"]:
        return False
    if "clearance_max" in rule and result.get("final_clearance_m", 1e99) > rule["clearance_max"]:
        return False
    if "transferred_min" in rule and result.get("transferred_kg", -1e99) < rule["transferred_min"]:
        return False
    if "transferred_max" in rule and result.get("transferred_kg", 1e99) > rule["transferred_max"]:
        return False
    if "metric_b_min" in rule and result.get("metric_b", -1e99) < rule["metric_b_min"]:
        return False
    if "metric_b_max" in rule and result.get("metric_b", 1e99) > rule["metric_b_max"]:
        return False
    if "peak_lateral_max" in rule and result.get("peak_lateral_load_n", 1e99) > rule["peak_lateral_max"]:
        return False
    if "clearance_min" in rule and result.get("final_clearance_m", -1e99) < rule["clearance_min"]:
        return False
    if rule.get("require_valid") and result.get("any_invalid_regime"):
        return False
    return True


def main() -> None:
    catalog = json.loads((ROOT / "scenarios" / "scenarios.json").read_text())
    report = []
    for scenario in catalog["scenarios"]:
        controls = [c for c in scenario["controls"] if c.get("type") != "choice"]
        passed = 0
        total = 0
        # One-at-a-time sweep around the reference, plus the default.
        trials = [scenario["defaults"], scenario["reference"]]
        for control in controls[:2]:
            key = control["key"]
            lo = float(control.get("min", 0))
            hi = float(control.get("max", 1))
            for frac in (0.0, 0.5, 1.0):
                trial = dict(scenario["reference"])
                trial[key] = lo + frac * (hi - lo)
                trials.append(trial)
        for trial in trials:
            total += 1
            if passes(run(trial), scenario["success"]):
                passed += 1
        report.append({"id": scenario["id"], "passed": passed, "total": total, "fraction": passed / total})
        print(f"{scenario['id']}: {passed}/{total} pass")
    out = ROOT / "docs" / "sweep_results.json"
    out.write_text(json.dumps(report, indent=2) + "\n")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
