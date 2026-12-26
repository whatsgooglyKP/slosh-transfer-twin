import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "build"))

import slosh_py


def test_frequency_matches_eucass_quote():
    freq = slosh_py.cylindrical_frequency_hz(0.115, 0.15, 9.81)
    assert abs(freq - 1.98) / 1.98 < 0.02


def test_seeded_run_is_repeatable():
    stack = slosh_py.representative_orbital_stack()
    req = slosh_py.SimRequest()
    req.stack = stack
    req.initial_state = slosh_py.default_initial_state(stack)
    req.duration_s = 0.5
    req.dt_s = 0.005
    req.output_dt_s = 0.05
    req.manual.axial_force_1_n = 500.0
    req.manual.axial_force_2_n = 500.0
    a = slosh_py.run_simulation(req)
    b = slosh_py.run_simulation(req)
    assert a["samples"][-1]["phi1_rad"] == b["samples"][-1]["phi1_rad"]
