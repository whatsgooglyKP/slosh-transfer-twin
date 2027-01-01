#!/usr/bin/env python3
"""Physics baseline scorecard for slosh-transfer-twin.

Runs reference checks with known analytic answers against the compiled C++
core (via the slosh_py bindings) and writes:
  baseline/baseline_scorecard.json
  baseline/BASELINE_SCORECARD.md

Every simulated number is produced by this script from the simulator output.
Checks the simulator cannot be evaluated against are recorded as NOT_MODELED.

Usage (from the repo root, after building):
  cmake -S . -B build -DCMAKE_CXX_COMPILER=g++ && cmake --build build -j
  python3 baseline/run_baseline.py
"""

from __future__ import annotations

import json
import math
import platform
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "build"))

import numpy as np  # noqa: E402
import slosh_py  # noqa: E402
from scipy.optimize import brentq  # noqa: E402
from scipy.signal import find_peaks  # noqa: E402
from scipy.special import jvp  # noqa: E402

# First root of J1'(xi) = 0, computed, not the rounded 1.841 used in the core.
XI11 = float(brentq(lambda x: jvp(1, x, 1), 1.5, 2.0))


def run(stack, state, duration_s, dt_s, output_dt_s, **kw):
    req = slosh_py.SimRequest()
    req.stack = stack
    req.initial_state = state
    req.duration_s = duration_s
    req.dt_s = dt_s
    req.output_dt_s = output_dt_s
    req.controller = "manual"
    for key, value in kw.items():
        if key.startswith("manual."):
            setattr(req.manual, key[7:], value)
        else:
            setattr(req, key, value)
    return slosh_py.run_simulation(req)


def downward_crossings(t, y):
    """Times where y crosses zero from positive to negative, linearly interpolated."""
    out = []
    for i in range(len(y) - 1):
        if y[i] > 0.0 >= y[i + 1]:
            out.append(t[i] + (t[i + 1] - t[i]) * y[i] / (y[i] - y[i + 1]))
    return np.array(out)


def frequency_from_crossings(t, y):
    c = downward_crossings(t, y)
    if len(c) < 3:
        return None, len(c)
    return float(1.0 / np.mean(np.diff(c))), len(c)


def series(result, key):
    s = result["samples"]
    return np.array([q["t_s"] for q in s]), np.array([q[key] for q in s])


def pct(sim, ref):
    return 100.0 * (sim - ref) / ref


def analytic_frequency_hz(accel, radius, fill_height):
    # Abramson, NASA SP-106 (1966), ch. 2; Dodge, NASA SP-106 update / SWRI (2000):
    # omega_n^2 = (a * xi_1n / R) * tanh(xi_1n * h / R), xi_11 = 1.8412.
    omega2 = (accel * XI11 / radius) * math.tanh(XI11 * fill_height / radius)
    return math.sqrt(omega2) / (2.0 * math.pi)


def bench_stack(h_over_r, damping_override):
    st = slosh_py.eucass_ground_tank()
    st.damping_override = damping_override
    radius = st.vehicle1.tank.radius_m
    for v in (st.vehicle1, st.vehicle2):
        v.tank.barrel_length_m = h_over_r * radius / 0.5
        v.tank.fill_fraction = 0.5
    return st


def mikishev_zeta(nu, accel, radius, fill_height):
    # Mikishev & Dorozhkin smooth-wall damping, as given by Yang & West,
    # AIAA 2012-4294 Eqs. (2)-(4) (NASA NTRS 20120015779):
    #   Re_inv = nu / sqrt(a R^3)
    #   zeta = 0.79 sqrt(Re_inv) [1 + (0.318/sinh(1.84 h/R)) (1 + (1 - h/R)/cosh(1.84 h/R))]
    #   bracket -> 1 for h/R > 1 (deep-tank limit, Dodge 2000 Eq. 2.6b).
    re_inv = nu / math.sqrt(accel * radius ** 3)
    zeta = 0.79 * math.sqrt(re_inv)
    hr = fill_height / radius
    if hr > 1.0:
        return zeta
    factor = 1.0 + (0.318 / math.sinh(1.84 * hr)) * (1.0 + (1.0 - hr) / math.cosh(1.84 * hr))
    return zeta * factor


def damping_ratio_from_peaks(t, p):
    idx, _ = find_peaks(p)
    times, amps = [], []
    for i in idx:
        y0, y1, y2 = p[i - 1], p[i], p[i + 1]
        d = (y0 - y2) / (2.0 * (y0 - 2.0 * y1 + y2))
        times.append(t[i] + d * (t[i + 1] - t[i]))
        amps.append(y1 - 0.25 * (y0 - y2) * d)
    times, amps = np.array(times), np.array(amps)
    if len(times) < 4:
        return None, len(times)
    slope = np.polyfit(times, np.log(amps), 1)[0]  # = -zeta * omega_n
    omega_d = 2.0 * math.pi / np.mean(np.diff(times))
    return float(-slope / math.sqrt(slope ** 2 + omega_d ** 2)), len(times)


def row(check, case, expected, simulated, err_pct, threshold, unit, status=None, note=""):
    if status is None:
        status = "PASS" if abs(err_pct) <= threshold else "FAIL"
    return {
        "check": check,
        "case": case,
        "expected": expected,
        "simulated": simulated,
        "error_pct": err_pct,
        "threshold_pct": threshold,
        "unit": unit,
        "status": status,
        "note": note,
    }


def check_frequency_vs_fill():
    rows = []
    for hr in (0.25, 0.5, 1.0, 1.3043, 2.0):
        st = bench_stack(hr, 0.0)
        radius = st.vehicle1.tank.radius_m
        h = st.vehicle1.tank.fill_fraction * st.vehicle1.tank.barrel_length_m
        g = st.gravity_mps2
        x = list(slosh_py.default_initial_state(st))
        x[3] = 0.03
        fa = analytic_frequency_hz(g, radius, h)
        res = run(st, x, 6.0 / fa, 0.0005, 0.0005)
        t, p = series(res, "phi1_rad")
        fs, n = frequency_from_crossings(t, p)
        rows.append(row(
            "C1 slosh frequency vs fill height",
            f"bench R={radius} m, h/R={hr:.4g}, g={g} m/s^2, undamped",
            fa, fs, pct(fs, fa), 1.0, "Hz",
            note=f"{n} downward zero crossings of phi1, dt=0.0005 s",
        ))
    return rows


def check_damping():
    rows = []
    nu_water = 1.007e-6  # Boisneau et al., EUCASS 2019-0841, Table 1 (as in core/src/fluids.cpp)
    for hr in (0.5, 1.3043, 2.0):
        st = bench_stack(hr, -1.0)  # -1 = use the Mikishev correlation
        radius = st.vehicle1.tank.radius_m
        h = st.vehicle1.tank.fill_fraction * st.vehicle1.tank.barrel_length_m
        x = list(slosh_py.default_initial_state(st))
        x[3] = 0.03
        res = run(st, x, 40.0, 0.001, 0.002)
        t, p = series(res, "phi1_rad")
        z, n = damping_ratio_from_peaks(t, p)
        zref = mikishev_zeta(nu_water, st.gravity_mps2, radius, h)
        rows.append(row(
            "C2 free-decay damping ratio",
            f"bench water, h/R={hr:.4g}, Mikishev correlation (damping_override=-1)",
            zref, z, pct(z, zref), 5.0, "-",
            note=f"log-decrement fit over {n} peaks of phi1",
        ))
    # Default bench configuration ships with a fixed override; record it for transparency.
    st = bench_stack(1.3043, slosh_py.eucass_ground_tank().damping_override)
    x = list(slosh_py.default_initial_state(st))
    x[3] = 0.03
    res = run(st, x, 40.0, 0.001, 0.002)
    t, p = series(res, "phi1_rad")
    z, n = damping_ratio_from_peaks(t, p)
    zref = mikishev_zeta(nu_water, st.gravity_mps2, st.vehicle1.tank.radius_m,
                         st.vehicle1.tank.fill_fraction * st.vehicle1.tank.barrel_length_m)
    rows.append(row(
        "C2 free-decay damping ratio",
        f"bench water, h/R=1.3043, repo default damping_override={st.damping_override}",
        zref, z, pct(z, zref), 5.0, "-",
        status="CONFIG_OVERRIDE",
        note=f"eucass_ground_tank() ships damping_override=0.01, a fixed assumption that replaces the Mikishev value; recorded, not scored as a model failure; {n} peaks",
    ))
    return rows


def check_low_gravity():
    rows = []
    # 3a: settling-thrust frequency scaling in orbit, f proportional to sqrt(a).
    for force in (2000.0, 20000.0, 100000.0):
        st = slosh_py.representative_orbital_stack()
        st.damping_override = 0.0
        radius = st.vehicle1.tank.radius_m
        h = st.vehicle1.tank.fill_fraction * st.vehicle1.tank.barrel_length_m
        x = list(slosh_py.default_initial_state(st))
        x[3] = 0.03
        kw = {"manual.axial_force_1_n": force, "manual.axial_force_2_n": force}
        probe = run(st, x, 1.0, 0.005, 0.5, **kw)
        a = probe["samples"][1]["accel_mps2"]
        bond = probe["samples"][1]["bond1"]
        fa = analytic_frequency_hz(a, radius, h)
        per = 1.0 / fa
        res = run(st, x, min(179.0, 6.0 * per), min(0.02, per / 500.0), per / 200.0, **kw)
        t, p = series(res, "phi1_rad")
        fs, n = frequency_from_crossings(t, p)
        rows.append(row(
            "C3a low-g settling frequency",
            f"orbital LOX stack, {force:.0f} N settling per vehicle, a={a:.5f} m/s^2, Bo={bond:.0f}",
            fa, fs, pct(fs, fa), 5.0, "Hz",
            note=f"free-flying docked stack vs fixed-tank formula; {n} crossings",
        ))
    # 3b: Bond regime labels.
    cases = []
    st = slosh_py.representative_orbital_stack()
    res = run(st, list(slosh_py.default_initial_state(st)), 1.0, 0.005, 0.5)
    cases.append(("orbital coast, no thrust", res["samples"][1]["bond1"], res["samples"][1]["regime1"]))
    for force in (2000.0,):
        res = run(st, list(slosh_py.default_initial_state(st)), 1.0, 0.005, 0.5,
                  **{"manual.axial_force_1_n": force, "manual.axial_force_2_n": force})
        cases.append((f"orbital, {force:.0f} N settling per vehicle", res["samples"][1]["bond1"],
                      res["samples"][1]["regime1"]))
    bench = slosh_py.eucass_ground_tank()
    res = run(bench, list(slosh_py.default_initial_state(bench)), 1.0, 0.005, 0.5)
    cases.append(("bench water tank, 1 g", res["samples"][1]["bond1"], res["samples"][1]["regime1"]))
    for name, bo, label in cases:
        # Expected label from Bo = rho a R^2 / sigma with the repo's own thresholds
        # (NTRS 20160008014: Bo < 10 surface-tension dominated).
        expected = "invalid_capillary" if bo < 1.0 else ("marginal_low_bond" if bo < 10.0 else "gravity_driven")
        rows.append(row("C3b Bond regime label", f"{name}, Bo={bo:.4g}", expected, label, 0.0 if label == expected else 100.0,
                        0.0, "label", note="label only; does not change the dynamics"))
    # 3c: capillary dynamics.
    st = slosh_py.representative_orbital_stack()
    x = list(slosh_py.default_initial_state(st))
    x[3] = 0.05
    x[11] = 0.01
    res = run(st, x, 20.0, 0.005, 1.0)
    t, p = series(res, "phi1_rad")
    drift = float(np.polyfit(t, p, 1)[0])
    rows.append(row(
        "C3c capillary (Bo << 1) slosh dynamics",
        f"orbital coast, Bo={res['samples'][1]['bond1']:.4g}, phi1(0)=0.05 rad, phi1_dot(0)=0.01 rad/s",
        "bounded capillary oscillation / reorientation set by surface tension", 
        f"phi1 drifts at {drift:.5f} rad/s (no restoring torque); phi1(20 s)={p[-1]:.4f} rad",
        None, None, "-", status="NOT_MODELED",
        note="Surface tension enters only the Bond label; the pendulum has no capillary stiffness.",
    ))
    return rows


def liquid_masses(stack, fill1, fill2):
    out = []
    for v, f in ((stack.vehicle1, fill1), (stack.vehicle2, fill2)):
        rho = slosh_py.fluid_by_id(v.tank.fluid_id).density_kg_m3
        out.append(rho * math.pi * v.tank.radius_m ** 2 * f * v.tank.barrel_length_m)
    return out


def check_mass_conservation():
    rows = []
    for rate, dur in ((40.0, 120.0), (100.0, 60.0), (-20.0, 60.0)):
        st = slosh_py.representative_orbital_stack()
        x = list(slosh_py.default_initial_state(st))
        x[3] = 0.05
        res = run(st, x, dur, 0.005, 0.5,
                  **{"manual.axial_force_1_n": 2000.0, "manual.axial_force_2_n": 2000.0,
                     "manual.transfer_rate_kg_s": rate})
        totals = np.array([sum(liquid_masses(st, q["fill1"], q["fill2"])) for q in res["samples"]])
        m0 = totals[0]
        drift = float((totals.max() - totals.min()) / m0)
        m1_0, m2_0 = liquid_masses(st, res["samples"][0]["fill1"], res["samples"][0]["fill2"])
        m1_f, m2_f = liquid_masses(st, res["final_fill1"], res["final_fill2"])
        rows.append(row(
            "C4 propellant mass conservation",
            f"transfer {rate:+.0f} kg/s for {dur:.0f} s (moved {m1_0 - m1_f:.1f} kg from tank 1; tank 2 gained {m2_f - m2_0:.1f} kg)",
            m0, float(totals[-1]), 100.0 * drift, 1.0e-6, "kg",
            note=f"max-min of total liquid mass over {len(totals)} samples, relative to initial",
        ))
    return rows


def check_bounds_and_fill_tracking():
    rows = []
    # Dodge pendulum length L1 = R / (xi tanh(xi h / R)); bob lateral offset = L1 sin(phi).
    for hr in (0.5, 1.3043):
        st = bench_stack(hr, -1.0)
        radius = st.vehicle1.tank.radius_m
        h = st.vehicle1.tank.fill_fraction * st.vehicle1.tank.barrel_length_m
        length = radius / (XI11 * math.tanh(XI11 * h / radius))
        x = list(slosh_py.default_initial_state(st))
        x[3] = 0.3
        res = run(st, x, 10.0, 0.001, 0.002,
                  pulse_force_n=20.0, pulse_start_s=1.0, pulse_duration_s=0.3)
        _, p = series(res, "phi1_rad")
        offset = float(np.max(np.abs(length * np.sin(p))))
        rows.append(row(
            "C5a slosh mass stays inside tank wall",
            f"bench h/R={hr:.4g}, phi1(0)=0.3 rad + 20 N lateral pulse",
            radius, offset, None, None, "m",
            status="PASS" if offset < radius else "FAIL",
            note="expected = tank radius (upper bound); simulated = max |L1 sin(phi1)|; error not applicable",
        ))
    # Fill-dependent frequency during transfer: compare simulated phi1 frequency in windows
    # against the analytic frequency at the fill recorded in that window.
    st = slosh_py.representative_orbital_stack()
    st.damping_override = 0.0
    radius = st.vehicle1.tank.radius_m
    barrel = st.vehicle1.tank.barrel_length_m
    x = list(slosh_py.default_initial_state(st))
    x[3] = 0.05
    force = 20000.0
    res = run(st, x, 175.0, 0.002, 0.01,
              **{"manual.axial_force_1_n": force, "manual.axial_force_2_n": force,
                 "manual.transfer_rate_kg_s": 170.0})
    a = res["samples"][1]["accel_mps2"]
    t, p = series(res, "phi1_rad")
    fill = np.array([q["fill1"] for q in res["samples"]])
    c = downward_crossings(t, p)
    # group crossings into windows of 3 consecutive periods
    step = max(3, (len(c) - 4) // 5)
    for k in range(0, len(c) - 3, step):
        seg = c[k:k + 4]
        fs = 3.0 / (seg[-1] - seg[0])
        mid = 0.5 * (seg[0] + seg[-1])
        h = float(np.interp(mid, t, fill)) * barrel
        fa = analytic_frequency_hz(a, radius, h)
        rows.append(row(
            "C5b frequency tracks fill during transfer",
            f"orbital LOX, +170 kg/s, t={mid:.1f} s, h/R={h / radius:.3f}, a={a:.4f} m/s^2",
            fa, float(fs), pct(fs, fa), 5.0, "Hz",
            note="3-period window of phi1",
        ))
    return rows


def git_commit():
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()
    except Exception:
        return "unknown"


def fmt(v):
    if v is None:
        return "n/a"
    if isinstance(v, float):
        return f"{v:.6g}"
    return str(v)


def main():
    rows = []
    rows += check_frequency_vs_fill()
    rows += check_damping()
    rows += check_low_gravity()
    rows += check_mass_conservation()
    rows += check_bounds_and_fill_tracking()
    scored = [r for r in rows if r["status"] in ("PASS", "FAIL")]
    summary = {
        "checks_scored": len(scored),
        "passed": sum(r["status"] == "PASS" for r in scored),
        "failed": sum(r["status"] == "FAIL" for r in scored),
        "not_modeled": sum(r["status"] == "NOT_MODELED" for r in rows),
        "config_override": sum(r["status"] == "CONFIG_OVERRIDE" for r in rows),
    }
    report = {
        "repo_commit": git_commit(),
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "python": platform.python_version(),
        "xi_11": XI11,
        "flight_qualified": False,
        "summary": summary,
        "rows": rows,
    }
    out_json = ROOT / "baseline" / "baseline_scorecard.json"
    out_json.write_text(json.dumps(report, indent=2) + "\n")

    lines = [
        "# Baseline physics scorecard",
        "",
        f"Generated by `python3 baseline/run_baseline.py` on repo commit `{report['repo_commit']}`. "
        "Every simulated value comes from the compiled C++ core through the `slosh_py` bindings. "
        "Not flight-qualified.",
        "",
        f"Scored rows: {summary['checks_scored']}. Passed: {summary['passed']}. "
        f"Failed: {summary['failed']}. Not modeled: {summary['not_modeled']}. "
        f"Configuration override (not scored): {summary['config_override']}.",
        "",
        "| Check | Case | Expected | Simulated | Error % | Threshold | Status |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        thr = "n/a" if r["threshold_pct"] is None else ("bound" if r["error_pct"] is None else f"{r['threshold_pct']:g}%")
        err = "n/a" if r["error_pct"] is None else f"{r['error_pct']:+.4g}"
        lines.append(
            f"| {r['check']} | {r['case']} | {fmt(r['expected'])} | {fmt(r['simulated'])} | {err} | {thr} | {r['status']} |"
        )
    lines += ["", "Notes per row:", ""]
    for r in rows:
        lines.append(f"- {r['check']} ({r['case']}): {r['note']}")
    (ROOT / "baseline" / "BASELINE_SCORECARD.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
