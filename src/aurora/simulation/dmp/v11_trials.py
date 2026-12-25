# Majd
"""Reproducible, physical V11 perturbations. All runs use PyBullet DIRECT."""

import contextlib
import csv
import io
import json
import random
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from aurora.paths import REPOSITORY_ROOT
from aurora.simulation.dmp.table_settings import CUP_DIAMETER_CM, DEFAULT_TABLE, LAB_GEOMETRY

OUT = REPOSITORY_ROOT / "outputs/v11/checks"
# First five columns in each saved V11 command, also used for joint perturbations.
JOINT_ORDER = ("elbow", "updown", "leftright", "upper", "wrist")
PICKUP_OFFSETS_CM = (-1, 1, -2, 2, -3, 3)


@dataclass(frozen=True)
class Case:
    name: str
    x_cm: float = 0
    y_cm: float = 0
    diameter_cm: float = CUP_DIAMETER_CM
    mass_g: float = 100
    friction: float = 1.5
    table_cm: float = 0
    bias_deg: tuple = (0, 0, 0, 0, 0)
    recenter: bool = False


def cases(extra=0, seed=11):
    if not 0 <= extra <= 1000:
        raise ValueError("Choose 0 to 1000 mixed trials.")
    yield Case("nominal")
    for field, values in (
        ("x_cm", PICKUP_OFFSETS_CM), ("y_cm", PICKUP_OFFSETS_CM),
        ("diameter_cm", (6, 8)), ("mass_g", (50, 150, 200)),
        ("friction", (0.8, 1.1, 2.0)), ("table_cm", (-2, 2)),
    ):
        for value in values:
            yield Case(f"{field} {value:g}", **{field: value})
    for i, name in enumerate(JOINT_ORDER):
        for sign in (-1, 1):
            bias = [0] * len(JOINT_ORDER)
            bias[i] = sign
            yield Case(f"{name} {sign:+d} deg", bias_deg=tuple(bias))
    # An ideal position observation is a separate comparison group.
    for field in ("x_cm", "y_cm"):
        for value in PICKUP_OFFSETS_CM:
            yield Case(f"observed {field} {value:g}", recenter=True, **{field: value})
    rng = random.Random(seed)
    for i in range(extra):
        mixed = Case(
            f"mixed {i + 1}", rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(6, 8),
            rng.uniform(50, 200), rng.uniform(.8, 2), rng.uniform(-2, 2),
            tuple(rng.uniform(-1, 1) for _ in JOINT_ORDER),
        )

        yield mixed
        yield replace(mixed, name=f"observed mixed {i + 1}", recenter=True)


def run_case(case):
    from aurora.simulation.dmp import v11 as sim

    # The physical world changes. The planner still sees the nominal lab.
    try:
        with contextlib.redirect_stdout(io.StringIO()):
            width, depth, height, gap = DEFAULT_TABLE
            sim.initialize(table=(width, depth, height + case.table_cm, gap), radius_m=case.diameter_cm / 200)
        position = sim.A + [case.x_cm / 100, case.y_cm / 100, .002]
        sim.p.resetBasePositionAndOrientation(sim.c, position, sim.s.target_start_orientation)
        if case.mass_g != 100:
            sim.p.changeDynamics(sim.c, -1, mass=case.mass_g / 1000)
        height_error = case.table_cm / 100
        sim.A = sim.A - [0, 0, height_error]
        sim.B = sim.B - [0, 0, height_error]
        if case.recenter:
            sim.A[:2] = position[:2]
        trace = sim.simulate(
            friction=case.friction, bias_deg=case.bias_deg if any(case.bias_deg) else None,
            table_error_m=height_error, capture=False,
        )
        result = sim.summarize(trace)
        return {**asdict(case), **result}
    finally:
        if sim.p.isConnected():
            sim.p.disconnect()


def sweep(extra=0, seed=11, workers=3, out=OUT, progress=print, cancel=None):
    import multiprocessing as mp

    jobs = list(cases(extra, seed))
    if not 1 <= workers <= 6:
        raise ValueError("Choose 1 to 6 simulation workers.")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    temp = out / "trials.pending.csv"
    with mp.get_context("spawn").Pool(workers) as pool, temp.open(
        "w", encoding="utf-8", newline=""
    ) as stream:
        results = pool.imap(run_case, jobs)
        for i in range(1, len(jobs) + 1):
            while True:
                if cancel is not None and cancel.is_set():
                    raise InterruptedError("Trials cancelled.")
                try:
                    row = results.next(timeout=.25)
                    break
                except mp.TimeoutError:
                    continue
            if i == 1:
                log = csv.DictWriter(stream, fieldnames=row)
                log.writeheader()
            log.writerow(row)
            stream.flush()
            rows.append(row)
            label = "PASS" if row["passed"] else "FAIL"
            detail = f"error {row['final_error_cm']:.2f} cm" if row["released"] else "no stable release"
            progress(f"{i}/{len(jobs)}  {label}  {row['name']}  |  {detail}")
    temp.replace(out / "trials.csv")
    report = dict(lab_geometry=LAB_GEOMETRY, table_cm=DEFAULT_TABLE, seed=seed, extra=extra, total=len(rows), passed=sum(r["passed"] for r in rows),
                  failed=[r["name"] for r in rows if not r["passed"]])
    for key, group in (
        ("fixed", [r for r in rows if not r["recenter"]]),
        ("offset", [r for r in rows if r["name"].startswith(("x_cm", "y_cm"))]),
        ("observed", [r for r in rows if r["name"].startswith(("observed x_cm", "observed y_cm"))]),
        ("mixed", [r for r in rows if r["name"].startswith("mixed ")]),
        ("observed_mixed", [r for r in rows if r["name"].startswith("observed mixed ")]),
    ):
        report[key] = [sum(r["passed"] for r in group), len(group)]
    (out / "robustness.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--extra", type=int, default=0)
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--workers", type=int, default=3)
    print(sweep(**vars(parser.parse_args())))
