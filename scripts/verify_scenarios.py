#!/usr/bin/env python3
"""Check that every scenario reference passes and every default fails."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CLI = ROOT / "build" / "slosh_cli"


def run(request: dict) -> dict:
    raw = subprocess.check_output([str(CLI)], input=json.dumps(request).encode())
    return json.loads(raw)


def passed(result: dict, rule: dict) -> bool:
    if "flag" in rule and bool(result.get("flag")) != bool(rule["flag"]):
        return False
    if "metric_a_max" in rule and result.get("metric_a", 1e99) > rule["metric_a_max"]:
        return False
    if "metric_a_min" in rule and result.get("metric_a", -1e99) < rule["metric_a_min"]:
        return False
    if "metric_b_max" in rule and result.get("metric_b", 1e99) > rule["metric_b_max"]:
        return False
    if "metric_b_min" in rule and result.get("metric_b", -1e99) < rule["metric_b_min"]:
        return False
    if "metric_c_min" in rule and result.get("metric_c", -1e99) < rule["metric_c_min"]:
        return False
    if "transferred_min" in rule and result.get("transferred_kg", -1e99) < rule["transferred_min"]:
        return False
    if "transferred_max" in rule and result.get("transferred_kg", 1e99) > rule["transferred_max"]:
        return False
    if "peak_lateral_max" in rule and result.get("peak_lateral_load_n", 1e99) > rule["peak_lateral_max"]:
        return False
    if "peak_slosh_max" in rule and result.get("peak_abs_slosh_rad", 1e99) > rule["peak_slosh_max"]:
        return False
    if "peak_slosh_min" in rule and result.get("peak_abs_slosh_rad", -1e99) < rule["peak_slosh_min"]:
        return False
    if rule.get("require_valid") and result.get("any_invalid_regime"):
        return False
    if "clearance_min" in rule and result.get("final_clearance_m", -1e99) < rule["clearance_min"]:
        return False
    if "clearance_max" in rule and result.get("final_clearance_m", 1e99) > rule["clearance_max"]:
        return False
    if "separation_rate_min" in rule and result.get("final_separation_rate_mps", -1e99) < rule["separation_rate_min"]:
        return False
    if "metric_c_max" in rule and result.get("metric_c", 1e99) > rule["metric_c_max"]:
        return False
    return True


def main() -> int:
    catalog = json.loads((ROOT / "scenarios" / "scenarios.json").read_text())
    failures = []
    for scenario in catalog["scenarios"]:
        ref = run(scenario["reference"])
        default = run(scenario["defaults"])
        ref_ok = passed(ref, scenario["success"])
        default_ok = passed(default, scenario["success"])
        print(f"{scenario['id']}: reference={'PASS' if ref_ok else 'FAIL'} default={'PASS' if default_ok else 'FAIL'}")
        if not ref_ok:
            failures.append(f"{scenario['id']} reference did not meet tolerances")
        if default_ok:
            failures.append(f"{scenario['id']} default unexpectedly passed")
    if failures:
        print("\n".join(failures))
        return 1
    print(f"All {len(catalog['scenarios'])} scenarios are solvable and defaults fail.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
