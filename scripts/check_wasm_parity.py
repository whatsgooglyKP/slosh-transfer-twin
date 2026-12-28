#!/usr/bin/env python3
"""Compare native CLI output with the committed WebAssembly build."""

from __future__ import annotations

import json
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REQUEST = {
    "plant": "orbital",
    "duration_s": 2.0,
    "dt_s": 0.005,
    "output_dt_s": 0.1,
    "controller": "pd",
    "axial_force_n": 2500,
    "phi1_0": 0.04,
}


def main() -> None:
    native = json.loads(
        subprocess.check_output([str(ROOT / "build" / "slosh_cli")], input=json.dumps(REQUEST).encode())
    )
    with tempfile.TemporaryDirectory() as tmp:
        js = Path(tmp) / "slosh.cjs"
        wasm = Path(tmp) / "slosh.wasm"
        shutil.copy(ROOT / "viz" / "public" / "wasm" / "slosh.js", js)
        shutil.copy(ROOT / "viz" / "public" / "wasm" / "slosh.wasm", wasm)
        script = f"""
const fs = require('fs');
const factory = require({json.dumps(str(js))});
(async () => {{
  const mod = await factory({{ wasmBinary: fs.readFileSync({json.dumps(str(wasm))}) }});
  const ptr = mod.ccall('slosh_run_json', 'number', ['string'], [{json.dumps(json.dumps(REQUEST))}]);
  process.stdout.write(mod.UTF8ToString(ptr));
}})().catch((err) => {{ console.error(err); process.exit(1); }});
"""
        wasm_result = json.loads(subprocess.check_output(["node", "-e", script]))
    delta = abs(native["peak_abs_slosh_rad"] - wasm_result["peak_abs_slosh_rad"])
    print(json.dumps({"peak_slosh_abs_delta": delta, "native": native["peak_abs_slosh_rad"], "wasm": wasm_result["peak_abs_slosh_rad"]}))
    if delta > 1.0e-9:
        raise SystemExit("native and WASM peak slosh disagree")


if __name__ == "__main__":
    main()
