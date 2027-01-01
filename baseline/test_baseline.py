"""Pytest wrapper for the physics baseline scorecard.

Run from the repo root after building:  python3 -m pytest baseline -q
The tests assert that the harness runs and that conservation/bounds hold.
Physics rows that miss their threshold are reported in the scorecard rather
than hidden; the frequency check is asserted because it is the core reference.
"""

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import run_baseline  # noqa: E402


def _rows():
    run_baseline.main()
    return json.loads((HERE / "baseline_scorecard.json").read_text())["rows"]


def test_scorecard_written_and_frequency_passes():
    rows = _rows()
    freq = [r for r in rows if r["check"].startswith("C1")]
    assert len(freq) == 5
    assert all(r["status"] == "PASS" for r in freq)


def test_mass_is_conserved_and_slosh_mass_stays_in_tank():
    rows = _rows()
    for r in rows:
        if r["check"].startswith(("C4", "C5a")):
            assert r["status"] == "PASS", r


def test_capillary_dynamics_marked_not_modeled():
    rows = _rows()
    cap = [r for r in rows if r["check"].startswith("C3c")]
    assert len(cap) == 1 and cap[0]["status"] == "NOT_MODELED"
