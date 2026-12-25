# Majd
"""Audit one saved V11 simulation at control rate, without opening a robot connection."""

import csv
import hashlib
import io
import json
from math import isfinite
from pathlib import Path

import numpy as np

from aurora.robot.axis_mapping import (
    MOTOR_TO_SIM,
    motor_target,
    validate_mapping,
    validate_waypoint_mapping,
)
from aurora.robot.can_protocol import (
    AXES,
    MAX_JOINT_SPEED_DPS,
    MAX_TRAVEL_DEG,
    MOTOR_AXES,
    ONE_SIDED_ARM_AXES,
    SERVO_AXES,
    SERVO_LIMITS,
)
from aurora.robot.mug_rehearsal import rehearse
from aurora.robot.mug_transfer import FINGERS, GRIP_STAGES, STAGES, load_plan
from aurora.robot.taught_limits import load_profile, servo_angle_bounds, validate_range
from aurora.simulation.dmp.table_settings import LAB_GEOMETRY, tabletop
from aurora.simulation.dmp.v11_trials import JOINT_ORDER, OUT
from aurora.simulation.interactive.settings import LEFT_ARM_LIMITS_DEG

PREVIEW = OUT.parent / "cup" / "preview.npz"
PHASES = ("rest", "swing", "bend", "align", "ready", "reach", "hold", "lift", "move",
          "down", "release", "back", "clear", "fold", "lower", "settle")
ENDPOINTS = ("rest", "ready", "reach", "hold", "lift", "move", "down", "release", "back")


def example():
    """Hypothetical operator calibration. Pulse endpoints from the hand firmware."""
    zeros = dict(elbow=0, updown=75, leftright=-40, upper=0, wrist=0)
    return {
        "example": True,
        "mapping": {k: {"sim_zero": value, "sim_per_robot": -1 if k == "updown" else 1}
                    for k, value in zeros.items()},
        "taught": {**{k: [0 if k in ONE_SIDED_ARM_AXES else -v, v] for k, v in MAX_TRAVEL_DEG.items()},
                   **{k: [500, 2500] for k in SERVO_AXES}},
        "pwm": dict(wrist=[500, 2500], thumb=[1400, 1900], index=[1100, 1900],
                    middle=[800, 1700], ring=[1400, 2200], pinky=[700, 1600]),
        "fingers": {k: [0, SERVO_LIMITS[k][0] * .8] for k in sorted(FINGERS)},
    }


def calibration(path=None):
    if path is None:
        return example()
    path = Path(path)
    config = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(config, dict):
        raise ValueError("Choose a V11 calibration bundle.")
    config["example"] = config.get("example") is not False
    if isinstance(config.get("mapping"), str):
        config["mapping"] = json.loads((path.parent / config["mapping"]).read_text(encoding="utf-8-sig"))
    validate_mapping(config.get("mapping"))
    if "host" in config and "channel" in config:
        # Only the existing local file is read. No Orin or network request.
        config["taught"] = load_profile(config["host"], config["channel"])
    for field, keys in (("taught", MOTOR_AXES), ("pwm", SERVO_AXES), ("fingers", FINGERS)):
        group = config.get(field)
        if not isinstance(group, dict) or set(group) != set(keys):
            raise ValueError(f"{field} needs entries for " + ", ".join(sorted(keys)))
        for key, pair in group.items():
            if (not isinstance(pair, list) or len(pair) != 2 or
                    not all(type(v) in (float, int) and isfinite(v) for v in pair)):
                raise ValueError(f"{field} / {key} needs two finite values.")
            if field == "fingers":
                if not 0 <= pair[0] < pair[1] <= SERVO_LIMITS[key][0]:
                    raise ValueError(f"Check open and grasp angles for {key}.")
            else:
                validate_range(key, *pair)
    return config


def valid_phases(phases):
    """Allow one recorded grip retry, only before lateral transport."""
    if not len(phases):
        return False
    sequence = tuple(phases[np.r_[True, phases[1:] != phases[:-1]]])
    hold = PHASES.index("hold")
    return sequence == PHASES or any(
        sequence == PHASES[:end] + ("reopen", "retarget") + PHASES[hold:]
        for end in (hold + 1, hold + 2)
    )


def read_trace(path=PREVIEW):
    if not path.is_file():
        raise ValueError("Run the V11 simulation first.")
    content = path.read_bytes()
    result_file = path.with_name("result.json")
    # Generated previews must travel with the successful result for that exact run.
    # Standalone diagnostic traces can be audited without a replay manifest.
    last = None
    if path.name == PREVIEW.name or result_file.is_file():
        try:
            last = json.loads(result_file.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise ValueError("Missing or unreadable V11 result. Simulate the lab setup again.") from exc
        if (
            not isinstance(last, dict)
            or last.get("passed") is not True
            or last.get("preview_sha256") != hashlib.sha256(content).hexdigest()
        ):
            raise ValueError("Missing or mismatched successful run. Simulate the lab setup again.")
    with np.load(io.BytesIO(content), allow_pickle=False) as data:
        if not {"commands", "phases", "hz", "grip_rad", "trajectory", "cup", "fingers",
                "table", "markers"} <= set(data.files):
            raise ValueError("Older preview. Run the V11 simulation again.")
        trace = {k: data[k] for k in data.files}
    if not np.array_equal(trace.get("lab_geometry"), LAB_GEOMETRY):
        raise ValueError("Lab dimensions changed or missing. Run the V11 simulation again.")
    if last is not None and (
        not np.array_equal(last.get("lab_geometry"), LAB_GEOMETRY)
        or not np.array_equal(last.get("table_cm"), trace["table"])
    ):
        raise ValueError("V11 result and preview layouts differ. Simulate the lab setup again.")
    tabletop(trace["table"], trace["markers"] if trace["markers"].size else None)
    q, phases = trace["commands"], trace["phases"]
    if (q.ndim != 2 or q.shape[1] != 6 or not len(q) or phases.shape != (len(q),)
            or not valid_phases(phases)
            or trace["hz"].shape or trace["hz"] != 240
            or trace["grip_rad"].shape or not 0 < trace["grip_rad"] <= 1.5
            or not np.isfinite(q).all()):
        raise ValueError("Invalid V11 command sequence.")
    for key, cols in (("trajectory", 7), ("cup", 7), ("fingers", 13)):
        if trace[key].shape != (len(q[::4]), cols) or not np.isfinite(trace[key]).all():
            raise ValueError(f"Invalid V11 {key} samples.")
    if not np.allclose(trace["trajectory"][:, 0], np.arange(len(q[::4])) / 60):
        raise ValueError("Mismatched V11 sample times.")
    return trace


def convert(trace, config):
    # V11 stores positive abduction. The twin and signed calibration use negative Z.
    q = trace["commands"]
    sim = dict(zip(JOINT_ORDER, (q[:, :5] * [1, 1, -1, 1, 1]).T, strict=True))
    targets = {k: motor_target(config["mapping"], k, angles) for k, angles in sim.items()}
    for key, (opened, closed) in config["fingers"].items():
        targets[key] = opened + (closed - opened) * q[:, 5] / float(trace["grip_rad"])
    return sim, targets


def project(phases, targets):
    """Diagnostic endpoints only. No pickup region or loadable live plan is produced."""
    stages = {}
    for stage, phase in zip(STAGES, ENDPOINTS, strict=True):
        end = np.flatnonzero(phases == phase)[-1]
        stages[stage] = {
            k: float(targets[k][end]) for k in MOTOR_AXES if (k in FINGERS) == (stage in GRIP_STAGES)
        }
    return stages


def inspect_axis(key, sim, targets, trace, config):
    angles = targets[key]
    if not np.isfinite(angles).all():
        raise ValueError(f"Nonfinite conversion for {key}.")
    limits = config["taught"][key]
    problems = []
    hz = int(trace["hz"])

    def flag(mask, reason):
        indices = np.flatnonzero(mask)
        if len(indices):
            i = indices[0]
            problems.append(f"{reason} at {trace['phases'][i]} {i / hz:.2f}s ({len(indices)} steps)")

    if key in sim:
        limit = LEFT_ARM_LIMITS_DEG[MOTOR_TO_SIM[key]]
        flag((sim[key] < limit.lower - 1e-6) | (sim[key] > limit.upper + 1e-6),
             f"Twin range {limit.lower:g} to {limit.upper:g} deg")
    if key in AXES:
        cap = MAX_TRAVEL_DEG[key]
        lower = max(limits[0], 0 if key in ONE_SIDED_ARM_AXES else -cap)
        upper = min(limits[1], cap)
        speed = MAX_JOINT_SPEED_DPS
        if abs(angles[0]) > .1:
            problems.append(f"Start {angles[0]:+.2f} deg from boot zero")
    else:
        lower, upper = servo_angle_bounds(key, limits, *config["pwm"][key])
        speed = SERVO_LIMITS[key][1]
    flag((angles < lower - 1e-7) | (angles > upper + 1e-7), "Motor / taught range")
    rates = abs(np.diff(angles, prepend=angles[0])) * hz
    flag(rates > speed + 1e-6, f"Speed above {speed:g} deg/s")
    result = dict(min_deg=float(min(angles)), max_deg=float(max(angles)), lower=lower, upper=upper,
                  peak_dps=float(max(rates)), cap_dps=speed, issues=problems)
    if key in sim:
        # Compare actual PyBullet pose against the matching 240 Hz commands.
        j = JOINT_ORDER.index(key)
        residual = trace["trajectory"][:, 1+j] - trace["commands"][::4, j]
        result["tracking_rms_deg"] = float(np.sqrt(np.mean(residual**2)))
        result["tracking_peak_deg"] = float(np.max(abs(residual)))
    return result


def audit(preview=PREVIEW, bundle=None, plan=None, out=OUT):
    trace = read_trace(preview)
    config = calibration(bundle)
    sim, targets = convert(trace, config)
    axes = {k: inspect_axis(k, sim, targets, trace, config) for k in MOTOR_AXES}
    limits = config["taught"]
    stages = load_plan(plan)[2] if plan else project(trace["phases"], targets)
    rehearsal = rehearse(stages, limits, config["pwm"])
    blockers = []
    if plan:
        try:
            validate_waypoint_mapping(config["mapping"], stages)
        except ValueError as exc:
            blockers.append(f"Taught plan conflicts with the camera twin. {exc}")
    if config["example"]:
        blockers.append("Example calibration. No measured boot, servo or finger calibration.")
    if any(row["issues"] for row in axes.values()):
        blockers.append("Trajectory conflicts listed by motor.")
    if rehearsal["error"]:
        blockers.append("Rehearsal stopped. " + rehearsal["error"])
    blockers += [
        "Separate nine-stage motion. It omits the V11 swing, fold and return to rest.",
        "No physical reference, fresh feedback, collision or grip verification offline.",
    ]
    factor = max(1., *(row["peak_dps"] / row["cap_dps"] for row in axes.values()))
    report = dict(
        offline=True, hardware_enabled=False, example=config["example"], blockers=blockers,
        samples=len(trace["commands"]), hz=int(trace["hz"]), slowdown_for_rate_caps=factor,
        stage_source=plan.name if plan else "V11 endpoints", axes=axes, rehearsal=rehearsal,
        table_cm=trace["table"].tolist(), marks=trace["markers"].tolist(),
        full_path_source=str(preview.name),
    )
    out.mkdir(parents=True, exist_ok=True)
    with (out / "motor-path.pending.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["phase", "time_s", "rate_limited_time_s", *MOTOR_AXES])
        for i, stage in enumerate(trace["phases"]):
            t = i / report["hz"]
            writer.writerow([stage, round(t, 6), round(t * factor, 6),
                             *(round(float(targets[k][i]), 6) for k in MOTOR_AXES)])
    (out / "motor-path.pending.csv").replace(out / "motor-path.csv")
    template = out / "calibration.example.json"
    if not template.exists():
        template.write_text(json.dumps(example(), indent=2), encoding="utf-8")
    (out / "audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    return report


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle", type=Path)
    parser.add_argument("--plan", type=Path)
    result = audit(**vars(parser.parse_args()))
    for key, row in result["axes"].items():
        print(key, f"{row['min_deg']:.2f} to {row['max_deg']:.2f} deg", *row["issues"], sep="  ")
    print("Virtual poses:", len(result["rehearsal"]["target_frames"]))
    print(*result["blockers"], sep="\n")
    print(OUT / "audit.json")
