# Majd, Christian
"""Collect a guided live tracking check using the simulator's existing signals."""

import csv
import math
from contextlib import suppress
from pathlib import Path
from statistics import mean, pstdev

from aurora.json_utils import write_json
from aurora.simulation.model.joint_limits import LEFT_ARM_LIMITS_DEG
from aurora.time_utils import utc_now

JOINTS = {
    "elbow_x": "elbow_flexion",
    "shoulder_y": "shoulder_flexion",
    "shoulder_z": "shoulder_abduction",
    "shoulder_x": "shoulder_rotation_proxy",
    "wrist_rotation": "wrist_rotation",
}
STAGES = (
    ("still", "Hold still with an open, relaxed hand for about three seconds.", None),
    ("elbow", "Bend and straighten only the elbow. Return to the starting pose.", "elbow_x"),
    ("forward", "Raise the upper arm forward, then lower it. Keep the elbow steady.", "shoulder_y"),
    (
        "sideways",
        "Raise the upper arm out to the side, then return. Keep your trunk still.",
        "shoulder_z",
    ),
    (
        "wrist",
        "Turn the forearm palm up and back. Keep the upper arm and elbow steady.",
        "wrist_rotation",
    ),
    *(
        (
            f"grip_{cycle}",
            f"Grip cycle {cycle} of 5. Hold open, grip, then release. Keep the arm still.",
            None,
        )
        for cycle in range(1, 6)
    ),
)
ANGLE_COLUMNS = (
    ("human_deg", "human"),
    ("target_deg", "target"),
    ("command_deg", "command"),
    ("simulated_deg", "simulated"),
)
FIELDS = (
    "time_s",
    "phase",
    "live_active",
    "calibration_valid",
    "camera_ready",
    "imu_ready",
    "upper_arm_imu_ready",
    "forearm_imu_ready",
    "body_reference",
    "source_status",
    "emg_activation",
    "grip_target",
    "grip_source",
    "commanded_grip",
    "target_at_joint_limit",
    *(f"{group}_{joint}" for group, _ in ANGLE_COLUMNS for joint in JOINTS),
)


def finite(value):
    return value if value is not None and math.isfinite(value) else None


class TrackingCheck:
    """Keep operator marks and derived measurements separate from the live controller."""

    def __init__(self, path: Path, *, mode, grip_source, camera_weight, side):
        self.path = path
        self.settings = {
            "mode": mode,
            "grip_source": grip_source,
            "camera_weight": camera_weight,
            "side": side,
        }
        self.phase = 0
        self.started_at = None
        self.next_sample = 0.0
        self.next_flush = 0.0
        self.status = "waiting"
        self.stream = None
        self.latest = None
        self.marks = []
        self.results = []
        self.rows = []

    @property
    def stage(self):
        return STAGES[self.phase]

    @staticmethod
    def ready(snapshot, active):
        return (
            active
            and snapshot is not None
            and snapshot.calibration_valid
            and (snapshot.camera_ready or snapshot.imu_ready)
        )

    def start(self, now):
        if self.status != "waiting":
            raise ValueError("This check has already started.")
        self.path.mkdir(parents=True, exist_ok=False)
        self.stream = (self.path / "tracking.csv").open("x", encoding="utf-8", newline="")
        self.writer = csv.DictWriter(self.stream, FIELDS)
        self.writer.writeheader()
        self.started_at = now
        self.created_utc = utc_now()
        self.next_flush = now + 1.0
        self.status = "running"

    def sample(self, now, snapshot, active, requested, measured, commanded_grip):
        if self.status != "running" or now < self.next_sample:
            return
        self.next_sample = now + 0.05
        valid = self.ready(snapshot, active)
        human = {
            joint: finite((snapshot.angles or {}).get(name)) if valid else None
            for joint, name in JOINTS.items()
        }
        targets = {
            joint: finite((snapshot.robot_targets or {}).get(joint)) if valid else None
            for joint in JOINTS
        }
        at_limits = []
        for joint, value in targets.items():
            limit = LEFT_ARM_LIMITS_DEG[joint]
            if value is not None and (
                math.isclose(value, limit.lower) or math.isclose(value, limit.upper)
            ):
                at_limits.append(joint)
        row = {
            "time_s": round(now - self.started_at, 4),
            "phase": self.stage[0],
            "live_active": bool(active),
            "calibration_valid": bool(snapshot and snapshot.calibration_valid),
            "camera_ready": bool(snapshot and snapshot.camera_ready),
            "imu_ready": bool(snapshot and snapshot.imu_ready),
            "upper_arm_imu_ready": bool(
                snapshot and snapshot.sensors.get("shoulder", {}).get("connected")
            ),
            "forearm_imu_ready": bool(
                snapshot and snapshot.sensors.get("wrist", {}).get("connected")
            ),
            "body_reference": snapshot.body_reference if snapshot else "",
            "source_status": snapshot.status if snapshot else "",
            "emg_activation": finite(snapshot.emg_activation) if valid else None,
            "grip_target": finite(snapshot.hand_curl) if valid else None,
            "grip_source": snapshot.grip_source if valid else "",
            "commanded_grip": finite(commanded_grip),
            "target_at_joint_limit": " ".join(at_limits),
        }
        signals = {"human": human, "target": targets, "command": requested, "simulated": measured}
        for group, signal in ANGLE_COLUMNS:
            row.update({f"{group}_{joint}": finite(signals[signal].get(joint)) for joint in JOINTS})
        self.writer.writerow(row)
        self.rows.append(row)
        self.latest = row if valid else None
        if now >= self.next_flush:
            self.stream.flush()
            self.next_flush = now + 1.0

    def mark(self, angle, now):
        phase, _, joint = self.stage
        sample = self.latest
        if (
            self.status != "running"
            or joint is None
            or sample is None
            or now - self.started_at - sample["time_s"] > 0.2
        ):
            raise ValueError("Wait for a fresh tracked angle in this step before marking a hold.")
        estimate = sample[f"human_deg_{joint}"]
        if estimate is None:
            raise ValueError("A referenced human estimate is unavailable for this joint.")
        if not math.isfinite(angle) or not -360.0 <= angle <= 360.0:
            raise ValueError("Enter a measured angle in degrees.")
        self.marks.append(
            {
                "phase": phase,
                "time_s": sample["time_s"],
                "joint": JOINTS[joint],
                "reference_deg": angle,
                "human_estimate_deg": estimate,
                "signed_error_deg": estimate - angle,
            }
        )

    def advance(self):
        if self.status != "running":
            return
        if self.phase + 1 == len(STAGES):
            self.finish()
            return
        self.summarize_stage()
        self.phase += 1

    def summarize_stage(self):
        phase = self.stage[0]
        result = {
            "phase": phase,
            "samples": len(self.rows),
            "tracking_samples": sum(
                row["live_active"]
                and row["calibration_valid"]
                and (row["camera_ready"] or row["imu_ready"])
                for row in self.rows
            ),
            "camera_trunk_samples": sum(
                row["body_reference"] == "camera_trunk" for row in self.rows
            ),
            "joints": {},
        }
        for joint, human_name in JOINTS.items():
            human = [
                row[f"human_deg_{joint}"]
                for row in self.rows
                if row[f"human_deg_{joint}"] is not None
            ]
            measured = [
                (
                    row[f"target_deg_{joint}"],
                    row[f"command_deg_{joint}"],
                    row[f"simulated_deg_{joint}"],
                )
                for row in self.rows
                if row[f"target_deg_{joint}"] is not None
                and row[f"simulated_deg_{joint}"] is not None
                and row[f"command_deg_{joint}"] is not None
            ]
            result["joints"][human_name] = {
                "human_range_deg": max(human) - min(human) if human else None,
                "still_std_deg": pstdev(human) if phase == "still" and len(human) > 1 else None,
                "first_to_last_tracked_deg": human[-1] - human[0] if len(human) > 1 else None,
                "target_at_limit_samples": sum(
                    joint in row["target_at_joint_limit"].split() for row in self.rows
                ),
                "target_to_simulated_mae_deg": mean(
                    abs(target - sim) for target, _, sim in measured
                )
                if measured
                else None,
                "command_to_simulated_mae_deg": mean(abs(cmd - sim) for _, cmd, sim in measured)
                if measured
                else None,
            }
        grip = [row["grip_target"] for row in self.rows if row["grip_target"] is not None]
        result["grip_valid_samples"] = len(grip)
        result["grip_target_range"] = [min(grip), max(grip)] if grip else None
        self.results.append(result)
        self.rows.clear()
        self.latest = None
        self.stream.flush()

    def finish(self, *, status="complete"):
        if self.status != "running":
            return False
        self.summarize_stage()
        self.stream.close()
        write_json(
            self.path / "summary.json",
            {
                "format_version": 1,
                "status": status,
                "created_utc": self.created_utc,
                "settings": self.settings,
                "sample_interval_s": 0.05,
                "stages": self.results,
                "independent_reference_marks": self.marks,
                "notes": [
                    "Operator-entered marks are single observations of a held angle.",
                    "Human angle error is available only for independently measured holds.",
                    "Robot targets and simulated angles use the simulation joint frame.",
                    "A target at a limit does not establish how far the human pose exceeded it.",
                    "Grip target ranges describe the command, not observed grasp success.",
                ],
            },
        )
        self.status = status
        return True

    def fail(self):
        self.status = "write_failed"
        if self.stream is not None:
            with suppress(OSError):
                self.stream.close()

    def close(self):
        return self.finish(status="partial")
