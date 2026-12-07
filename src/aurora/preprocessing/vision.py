# Jonas Gerne, Majd
from __future__ import annotations

import math
from dataclasses import dataclass
from statistics import median

from aurora.preprocessing.filters import CameraFilterConfig, EMARealtime, Point3DProcessor
from aurora.preprocessing.sensor_state import ArmPoseState, CameraState, HandPoseState

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
ARM_LANDMARK_IDS = {"shoulder": 11, "elbow": 13, "wrist": 15}  # Left arm, MediaPipe Pose
MAX_LIMITED_SHOULDER_DISPLACEMENT_M = 0.10
MAX_SHOULDER_BOUNDARY_TOLERANCE_M = 0.02


def elbow_flexion_deg(shoulder, elbow, wrist):
    """Angle between the two distal directions, with 0 degrees for a straight arm."""
    upper = tuple(end - start for start, end in zip(shoulder, elbow, strict=False))
    forearm = tuple(end - start for start, end in zip(elbow, wrist, strict=False))
    lengths = math.hypot(*upper) * math.hypot(*forearm)
    if lengths < 1e-10:
        return None
    cosine = sum(a * b for a, b in zip(upper, forearm, strict=False)) / lengths
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def index_camera_frames(frames):
    """Keep the first row for each timestamp and describe the file-order anomalies."""
    indexed = {}
    missing = duplicates = backward = 0
    previous = None
    for frame in frames:
        stamp = frame.get("host_monotonic_ns")
        if stamp is None:
            missing += 1
            continue
        stamp = int(stamp)
        if stamp in indexed:
            duplicates += 1
        else:
            backward += previous is not None and stamp < previous
            indexed[stamp] = frame
        previous = stamp if previous is None else max(previous, stamp)
    return indexed, {
        "missing_timestamp": missing,
        "duplicates": duplicates,
        "out_of_order": backward,
    }


@dataclass
class VisionConfig:
    position_alpha: float = 0.2
    finger_alpha: float = 0.5
    minimum_visibility: float = 0.5
    max_position_jump_m: float = 0.25
    max_tracking_gap_s: float = 0.5
    shoulder_mode: str = "limited"  # original, limited, fixed
    shoulder_reference_window_s: float = 1.0
    shoulder_max_displacement_m: float = 0.05
    shoulder_boundary_tolerance_m: float = MAX_SHOULDER_BOUNDARY_TOLERANCE_M
    shoulder_reference_min_samples: int = 3
    shoulder_persistent_frames: int = 3

    def __post_init__(self):
        if self.shoulder_mode not in ("original", "limited", "fixed"):
            raise ValueError("Shoulder mode must be original, limited or fixed")
        if not (
            math.isfinite(self.shoulder_reference_window_s)
            and self.shoulder_reference_window_s > 0
            and math.isfinite(self.shoulder_max_displacement_m)
            and self.shoulder_max_displacement_m > 0
            and self.shoulder_reference_min_samples >= 2
            and self.shoulder_persistent_frames >= 2
        ):
            raise ValueError("Invalid shoulder calibration or outlier settings")
        if (
            self.shoulder_mode == "limited"
            and self.shoulder_max_displacement_m > MAX_LIMITED_SHOULDER_DISPLACEMENT_M
        ):
            raise ValueError("Limited shoulder displacement cannot exceed 0.10 m")
        if not 0 <= self.shoulder_boundary_tolerance_m <= MAX_SHOULDER_BOUNDARY_TOLERANCE_M:
            raise ValueError("Shoulder boundary tolerance must be between 0 and 0.02 m")


class VisionProcessor:
    """Process one camera observation at a time, online or from a recording.
    Input:  pose.json entries from `data` and `observations`.
    Output: CameraState, ready for the shared SensorState.
    Positions use the recorded `keypoints_camera_m` frame, unchanged.
    No camera/IMU coordinate alignment or clock correction is done here.
    """

    def __init__(self, config: VisionConfig | None = None):
        self.config = config or VisionConfig()
        point_cfg = CameraFilterConfig(
            smoothing_alpha=self.config.position_alpha,
            minimum_visibility=self.config.minimum_visibility,
            max_position_jump_m=self.config.max_position_jump_m,
        )
        self.points = {name: Point3DProcessor(point_cfg) for name in ARM_LANDMARK_IDS}
        self.finger_filters = {name: EMARealtime(self.config.finger_alpha) for name in FINGERS}
        self.grip_reference: dict[str, tuple[float, float]] | None = None
        self.previous_timestamp_ns: int | None = None
        self.previous_finger_curl: tuple[int, dict[str, float]] | None = None
        self.previous_grip: tuple[int, float] | None = None
        self.shoulder_reference: tuple[float, float, float] | None = None
        self.shoulder_deviation_count = 0
        self.near_boundary_count = 0
        self.previous_near_boundary = None
        self.recording_stats: dict[str, int] = {}
        self.side = "left"

    def calibrate_shoulder(self, observations: list[tuple[float, float, float]]) -> bool:
        """Set a reference from validated measurements during a stationary interval."""
        self.shoulder_reference = None
        self.shoulder_deviation_count = 0
        self.near_boundary_count = 0
        self.previous_near_boundary = None
        self.points["shoulder"].reset()
        if len(observations) < self.config.shoulder_reference_min_samples:
            return False
        centre = tuple(median(axis) for axis in zip(*observations, strict=False))
        inliers = [
            p
            for p in observations
            if math.dist(p, centre) <= self.config.shoulder_max_displacement_m
        ]
        # A reference requires a majority of spatially consistent samples.
        if len(inliers) < self.config.shoulder_reference_min_samples or len(inliers) * 2 <= len(
            observations
        ):
            return False
        self.shoulder_reference = tuple(median(axis) for axis in zip(*inliers, strict=False))
        return True

    def calibrate_grip(
        self,
        open_curl: dict[str, float],
        closed_curl: dict[str, float],
    ) -> None:
        """Set measured open/closed finger-curl references (degrees).
        Use the same finger names as `finger_curl_deg` in pose.json.
        Do not call this until the reference capture is verified.
        """
        reference = {}
        for name in ("index", "middle", "ring", "pinky"):
            opened = float(open_curl[name])
            closed = float(closed_curl[name])
            if not (math.isfinite(opened) and math.isfinite(closed)):
                raise ValueError(f"Non-finite grip reference for {name}")
            if closed <= opened:
                raise ValueError(f"Closed reference must exceed open for {name}")
            reference[name] = (opened, closed)
        self.grip_reference = reference
        self.previous_grip = None

    def reset(self) -> None:
        for processor in self.points.values():
            processor.reset()
        for filt in self.finger_filters.values():
            filt.reset()
        self.previous_timestamp_ns = None
        self.previous_finger_curl = None
        self.previous_grip = None
        self.shoulder_deviation_count = 0
        self.near_boundary_count = 0
        self.previous_near_boundary = None
        # Calibration references survive tracking gaps.

    def _bounded_shoulder_target(self, point, reference, deviation):
        """Retain a reduced displacement only for consistent near-boundary points."""
        limit = self.config.shoulder_max_displacement_m
        tolerance = self.config.shoulder_boundary_tolerance_m
        if deviation is None or not limit < deviation < limit + tolerance:
            self.near_boundary_count = 0
            self.previous_near_boundary = None
            return None

        previous = self.previous_near_boundary
        if previous is not None and math.dist(previous, point) <= tolerance:
            self.near_boundary_count += 1
        else:
            self.near_boundary_count = 1
        self.previous_near_boundary = point
        if self.near_boundary_count < self.config.shoulder_persistent_frames:
            return None

        # Fade from the sphere's surface to the reference across the tolerance.
        scale = (limit / deviation) * (1 - (deviation - limit) / tolerance)
        return tuple(
            start + (value - start) * scale for start, value in zip(reference, point, strict=False)
        )

    @staticmethod
    def _point(value: object) -> tuple[float, float, float] | None:
        if not isinstance(value, (list, tuple)) or len(value) != 3:
            return None
        try:
            point = tuple(float(v) for v in value)
        except (ValueError, TypeError):
            return None
        if not all(math.isfinite(v) for v in point):
            return None
        return point

    @staticmethod
    def _visibility(obs: dict, landmark_id: int) -> float:
        landmarks = obs.get("pose_landmarks")
        if not isinstance(landmarks, list) or len(landmarks) <= landmark_id:
            return 0.0  # Unknown confidence must not count as visible.
        entry = landmarks[landmark_id]
        try:
            value = float(entry[3])
        except (IndexError, TypeError, ValueError):
            return 0.0
        return value if math.isfinite(value) else 0.0

    def _arm_point(self, pose, observation, name):
        points = pose.get("keypoints_camera_m") or {}
        landmark_id = ARM_LANDMARK_IDS[name] + (self.side == "right")
        point = self._point(points.get(f"{self.side}_{name}"))
        visible = self._visibility(observation, landmark_id)
        depth_valid = bool(observation.get("depth_valid", False))
        arm_visible = bool(observation.get("arm_visible", False))
        valid = (
            point is not None
            and arm_visible
            and depth_valid
            and visible >= self.config.minimum_visibility
        )
        return point, valid

    def update(self, pose: dict, observation: dict) -> CameraState:
        """`pose` is one entry in data; `observation` the matching entry.

        Both must refer to the same camera frame.
        """
        timestamp_ns = int(observation["host_monotonic_ns"])
        if int(pose["host_monotonic_ns"]) != timestamp_ns:
            raise ValueError("Pose and observation timestamps do not match")

        if self.previous_timestamp_ns is not None:
            dt = (timestamp_ns - self.previous_timestamp_ns) * 1e-9
            if dt <= 0:
                raise ValueError("Vision timestamps must be increasing")
            if dt > self.config.max_tracking_gap_s:
                self.reset()
        self.previous_timestamp_ns = timestamp_ns

        # ---- Arm: stereo-depth-derived positions, in metres ----
        arm_points = {}
        for name in ("elbow", "wrist"):
            raw, valid = self._arm_point(pose, observation, name)
            arm_points[name] = self.points[name].update(raw, 1.0, valid)

        shoulder_raw, shoulder_valid = self._arm_point(pose, observation, "shoulder")
        reference = self.shoulder_reference
        deviation = (
            math.dist(shoulder_raw, reference) if shoulder_raw is not None and reference else None
        )
        outside = (
            shoulder_valid
            and deviation is not None
            and deviation > self.config.shoulder_max_displacement_m
        )
        self.shoulder_deviation_count = self.shoulder_deviation_count + 1 if outside else 0
        mode = self.config.shoulder_mode
        rejected = bool(outside and mode in ("limited", "fixed"))
        bounded_target = None
        if mode == "limited":
            bounded_target = self._bounded_shoulder_target(
                shoulder_raw,
                reference,
                deviation if shoulder_valid else None,
            )
        bounded = bounded_target is not None
        substituted = reference is not None and (
            mode == "fixed"
            or (mode == "limited" and not bounded and (rejected or not shoulder_valid))
        )
        if mode == "limited" and reference is None:
            shoulder = None  # The displacement limit cannot be applied without a reference.
        elif mode == "fixed" and reference is not None:
            shoulder = reference
        elif bounded:
            shoulder = self.points["shoulder"].update(bounded_target, 1.0, True, check_jump=False)
        elif substituted:
            # The reference is a known target inside the sphere. The existing
            # EMA moves toward it without ever consuming the rejected point.
            shoulder = self.points["shoulder"].update(reference, 1.0, True, check_jump=False)
        else:
            shoulder = self.points["shoulder"].update(shoulder_raw, 1.0, shoulder_valid)
        arm_points["shoulder"] = shoulder

        arm_valid = all(v is not None for v in arm_points.values())
        angles = pose.get("angles_deg") or {}
        shoulder_angles = {}
        for name in ("shoulder_flexion", "shoulder_abduction", "shoulder_rotation_proxy"):
            if arm_valid and shoulder_valid and not rejected and angles.get(name) is not None:
                value = float(angles[name])
                if math.isfinite(value):
                    shoulder_angles[name] = value
        try:
            elbow_raw = float(angles.get("elbow_flexion"))
        except (TypeError, ValueError):
            elbow_raw = None
        if elbow_raw is not None and not math.isfinite(elbow_raw):
            elbow_raw = None
        elbow_angle = elbow_source = None
        if arm_valid and reference is not None and mode in ("limited", "fixed"):
            # Use the same geometry before, during and after a substitution.
            elbow_angle = elbow_flexion_deg(shoulder, arm_points["elbow"], arm_points["wrist"])
            if elbow_angle is not None:
                if bounded:
                    elbow_source = "bounded_shoulder"
                else:
                    elbow_source = "substituted_shoulder" if substituted else "filtered_geometry"
        elif arm_valid and shoulder_valid and elbow_raw is not None:
            elbow_angle = elbow_raw
            elbow_source = "camera_pose"

        arm = ArmPoseState(
            shoulder=arm_points["shoulder"],
            elbow=arm_points["elbow"],
            wrist=arm_points["wrist"],
            elbow_angle=elbow_angle,
            shoulder_angles=shoulder_angles,
            valid=arm_valid,
            shoulder_raw=shoulder_raw,
            shoulder_reference=reference,
            shoulder_deviation_m=deviation,
            shoulder_measurement_valid=shoulder_valid,
            shoulder_rejected=rejected or (shoulder_valid and shoulder is None),
            shoulder_substituted=substituted,
            shoulder_persistent_deviation=self.shoulder_deviation_count
            >= self.config.shoulder_persistent_frames,
            elbow_angle_raw=elbow_raw,
            elbow_angle_source=elbow_source,
            shoulder_bounded=bounded,
        )

        # ---- Hand: existing finger-curl estimates, in degrees ----
        hand = HandPoseState()
        raw_curl = observation.get("finger_curl_deg") or {}
        hand_visible = bool(observation.get("hand_visible", False))
        if hand_visible and isinstance(raw_curl, dict):
            for name in FINGERS:
                if name not in raw_curl:
                    continue
                try:
                    value = float(raw_curl[name])
                except (ValueError, TypeError):
                    continue
                if math.isfinite(value):
                    hand.finger_curl[name] = self.finger_filters[name].update(value)

        # Require all four non-thumb fingers for a usable grip estimate.
        required = ("index", "middle", "ring", "pinky")
        hand.tracking_valid = hand_visible and all(name in hand.finger_curl for name in required)
        if not hand.tracking_valid:
            self.previous_finger_curl = None
            self.previous_grip = None
            for filt in self.finger_filters.values():
                filt.reset()  # Do not smooth across an occlusion.
            hand.finger_curl.clear()
        else:
            if self.previous_finger_curl is not None:
                previous_ns, previous_curl = self.previous_finger_curl
                dt = (timestamp_ns - previous_ns) * 1e-9
                if 0 < dt <= self.config.max_tracking_gap_s:
                    hand.finger_curl_velocity = {
                        name: (value - previous_curl[name]) / dt
                        for name, value in hand.finger_curl.items()
                        if name in previous_curl
                    }
            self.previous_finger_curl = (timestamp_ns, hand.finger_curl.copy())

        if hand.tracking_valid and self.grip_reference is not None:
            fractions = []
            for name in required:
                opened, closed = self.grip_reference[name]
                fraction = (hand.finger_curl[name] - opened) / (closed - opened)
                fractions.append(max(0.0, min(1.0, fraction)))
            hand.grip_closure = sum(fractions) / len(fractions)
            if self.previous_grip is not None:
                old_t, old_grip = self.previous_grip
                dt = (timestamp_ns - old_t) * 1e-9
                if 0 < dt <= self.config.max_tracking_gap_s:
                    hand.grip_velocity = (hand.grip_closure - old_grip) / dt
            self.previous_grip = (timestamp_ns, hand.grip_closure)

        # No calibrated per-frame tracking confidence is exposed in this format.
        hand.confidence = None
        return CameraState(timestamp_ns=timestamp_ns, arm=arm, hand=hand)

    def process_recording(self, recording: dict) -> list[CameraState]:
        """Match pose and observations using camera timestamps."""

        poses = recording.get("data", [])
        observations = recording.get("observations", [])

        self.reset()
        self.shoulder_reference = None
        self.side = recording.get("side") or "left"
        pose_by_time, pose_stats = index_camera_frames(poses)
        obs_by_time, obs_stats = index_camera_frames(observations)
        matched = sorted(pose_by_time.keys() & obs_by_time.keys())
        self.recording_stats = {
            **{f"pose_{key}": value for key, value in pose_stats.items()},
            **{f"observation_{key}": value for key, value in obs_stats.items()},
            "unmatched_pose": len(pose_by_time) - len(matched),
            "unmatched_observation": len(obs_by_time) - len(matched),
        }
        if matched and self.config.shoulder_mode != "original":
            end = matched[0] + round(self.config.shoulder_reference_window_s * 1e9)
            calibration = []
            for timestamp in matched:
                if timestamp >= end:
                    break
                point, valid = self._arm_point(
                    pose_by_time[timestamp], obs_by_time[timestamp], "shoulder"
                )
                if valid:
                    calibration.append(point)
            self.calibrate_shoulder(calibration)
            self.recording_stats["shoulder_calibration_observations"] = len(calibration)

        states = [self.update(pose_by_time[t], obs_by_time[t]) for t in matched]

        print(
            f"Vision: {len(poses)} pose frames, "
            f"{len(observations)} observations, "
            f"{len(states)} matched, "
            f"{self.recording_stats['unmatched_pose']} unmatched pose frames"
        )

        return states
