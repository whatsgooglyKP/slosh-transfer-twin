"""Locate the compiled pybind11 module without requiring an install step."""

from __future__ import annotations

import sys
from pathlib import Path


def repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def ensure_native_module() -> None:
    build = repo_root() / "build"
    if str(build) not in sys.path:
        sys.path.insert(0, str(build))
