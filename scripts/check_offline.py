# Majd
"""Run local, hardware-free AURORA experiments in a fresh output directory."""

from __future__ import annotations

import argparse
import json
import os
import platform
import subprocess
import sys
from datetime import datetime, timezone
from importlib.metadata import version
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from aurora.simulation.dmp.table_settings import DEFAULT_TABLE, LAB_GEOMETRY
from aurora.simulation.dmp.v11_trials import Case, run_case, sweep


def revision(*args: str) -> str | None:
    try:
        return subprocess.check_output(
            ["git", *args], cwd=ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="Run the full 101-case V11 sweep")
    parser.add_argument("--workers", type=int, choices=range(1, 7), default=3)
    args = parser.parse_args()
    now = datetime.now(timezone.utc)
    out = ROOT / "outputs/validation" / now.strftime("%Y%m%dT%H%M%S_%fZ")
    out.mkdir(parents=True, exist_ok=False)
    print(f"Saving offline checks in {out}", flush=True)
    state = revision("status", "--porcelain")
    settings = {
        "started_utc": now.isoformat(),
        "commit": revision("rev-parse", "HEAD"),
        "local_changes": None if state is None else bool(state),
        "python": platform.python_version(),
        "packages": {name: version(name) for name in ("numpy", "scipy", "pybullet", "matplotlib")},
        "v11": {"extra": 28, "seed": 11, "workers": args.workers} if args.full else "nominal",
        "fusion": "synthetic",
        "v11_controller": "range, simulated joint readback, grip checks and one tactile retry",
        "table_cm": DEFAULT_TABLE,
        "lab_geometry": LAB_GEOMETRY,
    }
    (out / "settings.json").write_text(json.dumps(settings, indent=2), encoding="utf-8")
    subprocess.run(
        [
            sys.executable,
            "-m",
            "aurora.sensors.fusion_comparison",
            "--synthetic",
            "--output",
            str(out / "fusion"),
        ],
        cwd=ROOT,
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
        check=True,
    )
    if args.full:
        summary = sweep(**settings["v11"], out=out)
        print(f"V11 stress cases passed: {summary['passed']}/{summary['total']}")
        nominal_passed = "nominal" not in summary["failed"]
    else:
        row = run_case(Case("nominal"))
        row["table_height_offset_cm"] = row.pop("table_cm")
        row.update(table_cm=DEFAULT_TABLE, lab_geometry=LAB_GEOMETRY)
        (out / "nominal.json").write_text(json.dumps(row, indent=2), encoding="utf-8")
        nominal_passed = row["passed"]
    print("Nominal V11:", "PASS" if nominal_passed else "FAIL")
    return 0 if nominal_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
