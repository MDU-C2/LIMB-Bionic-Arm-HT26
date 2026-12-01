# Christian och Majd
"""Play a four-joint DMP trajectory and optional grip on the LIMB PyBullet model."""

from __future__ import annotations

import argparse
import contextlib
import math
import time
from itertools import repeat
from pathlib import Path

import numpy as np
import pybullet as p

from aurora.paths import RESOURCE_DIRECTORY
from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.simulation.dmp.trajectory_io import (
    load_dmp_signals,
    load_dmp_trajectory,
    resolve_saved_dmp_rollout_path,
)
from aurora.simulation.interactive.arm_control import URDF_TO_LOGICAL_JOINT
from aurora.simulation.model.joint_limits import (
    DMP_JOINT_NAMES,
    HARDWARE_JOINT_LIMITS_DEG,
    clamp_dmp_vector,
    finger_joint_angles_rad,
    shared_grip_step,
)
from aurora.simulation.model.robot_model import JOINT_MAPPING, joint_index, load_left_arm

EXAMPLE_PATH = RESOURCE_DIRECTORY / "examples" / "simulation" / "demo"


def speed_limited_step_times(
    trajectory: np.ndarray,
    requested_dt: float,
    grip_trajectory: np.ndarray | None = None,
) -> np.ndarray:
    """Return a safe interval for each trajectory sample."""
    step_times = np.full(len(trajectory), requested_dt, dtype=float)
    if len(trajectory) < 2:
        return step_times

    differences = np.diff(trajectory, axis=0)
    for column, name in enumerate(DMP_JOINT_NAMES):
        limit = HARDWARE_JOINT_LIMITS_DEG[name]
        positive_speed = math.radians(limit.speed_positive)
        negative_speed = math.radians(limit.speed_negative)
        speeds = np.where(differences[:, column] >= 0, positive_speed, negative_speed)
        step_times[1:] = np.maximum(
            step_times[1:],
            np.abs(differences[:, column]) / speeds,
        )
    if grip_trajectory is not None:
        grip = np.asarray(grip_trajectory, dtype=float)
        if grip.shape != (len(trajectory),) or not np.all(np.isfinite(grip)):
            raise ValueError("Grip trajectory must have one finite value per arm sample")
        if not np.all((grip >= 0) & (grip <= 1)):
            raise ValueError("Grip trajectory must be normalized between 0 and 1")
        normalized_speed = shared_grip_step(1.0, 1.0, 1.0)
        step_times[1:] = np.maximum(
            step_times[1:],
            np.abs(np.diff(grip)) / normalized_speed,
        )
    return step_times


def main() -> None:
    """Parse options, load a trajectory, and play it in PyBullet."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path", type=Path, default=EXAMPLE_PATH)
    parser.add_argument(
        "--source",
        choices=["clean", "raw"],
        default="clean",
        help="Prefer clean or raw input, falling back to compatible available data",
    )
    parser.add_argument(
        "--refit",
        action="store_true",
        help="Fit a DMP from angles.npz instead of loading the saved rollout",
    )
    parser.add_argument("--loop", action="store_true")
    parser.add_argument(
        "--duration-scale",
        type=float,
        default=1.0,
        help="Multiply saved trajectory duration: 0.5 faster, 2 slower",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Run once without opening a window or waiting in real time",
    )
    args = parser.parse_args()
    if not math.isfinite(args.duration_scale) or not 0.25 <= args.duration_scale <= 4:
        parser.error("--duration-scale must be between 0.25 and 4")
    enable_ctrl_break_as_interrupt(stdin_stop=True)
    if args.loop and args.headless:
        parser.error("--loop and --headless cannot be combined")
    if not args.path.is_dir():
        raise FileNotFoundError(f"Trial directory not found: {args.path}")

    saved = resolve_saved_dmp_rollout_path(args.path, args.source)
    if saved is not None and not args.refit:
        expected_suffix = f"dmp_rollout_{args.source}.npz"
        if not saved.name.endswith(expected_suffix):
            print(f"Requested {args.source} rollout not found; using {saved.name}")
        print(f"Loading saved DMP rollout: {saved}")
    else:
        print(
            f"Fitting a DMP from {args.source}-preferred angles "
            "(15 basis functions; explicit timing if available, otherwise one second)"
        )
    requested, dt = load_dmp_trajectory(
        args.path,
        rollout_source=args.source,
        prefer_saved_rollout=not args.refit,
    )
    signals = load_dmp_signals(args.path, rollout_source=args.source)
    grip_trajectory = signals.get("grip_target")
    if grip_trajectory is not None and len(grip_trajectory) != len(requested):
        raise ValueError("Grip trajectory length does not match the DMP arm trajectory")
    dt *= args.duration_scale
    trajectory = clamp_dmp_vector(requested)
    step_times = speed_limited_step_times(trajectory, dt, grip_trajectory)
    clipped = int(np.count_nonzero(requested != trajectory))
    print(f"Trajectory: {len(trajectory)} samples, dt={dt:.6f} s; {clipped} values clipped")
    slowed_steps = int(np.count_nonzero(step_times > dt * 1.000001))
    if slowed_steps:
        print(
            f"Playback duration increased from {len(trajectory) * dt:.2f} s to "
            f"{float(np.sum(step_times)):.2f} s for motor speeds "
            f"({slowed_steps} slowed steps)"
        )
    if clipped:
        clipped_by_joint = np.count_nonzero(requested != trajectory, axis=0)
        details = ", ".join(
            f"{JOINT_MAPPING[index][0]}={int(count)}"
            for index, count in enumerate(clipped_by_joint)
            if count
        )
        print(f"Clipped by joint: {details}")
    if args.loop:
        restart_jump_deg = np.rad2deg(np.abs(trajectory[0] - trajectory[-1]))
        discontinuities = ", ".join(
            f"{JOINT_MAPPING[index][0]}={jump:.1f} deg"
            for index, jump in enumerate(restart_jump_deg)
            if jump > 5.0
        )
        if discontinuities:
            print(f"Warning: loop restart has a visible jump ({discontinuities})")

    connection = p.connect(p.DIRECT if args.headless else p.GUI)
    if connection < 0:
        raise RuntimeError("Could not connect to PyBullet")
    try:
        if not args.headless:
            for preview in (
                p.COV_ENABLE_RGB_BUFFER_PREVIEW,
                p.COV_ENABLE_DEPTH_BUFFER_PREVIEW,
                p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW,
            ):
                p.configureDebugVisualizer(preview, 0)
        p.setGravity(0, 0, 0)
        robot = load_left_arm(
            p,
            base_position=(0, 0, 0),
            base_orientation=p.getQuaternionFromEuler((math.pi / 2, 0, math.pi / 2)),
        )
        joint_ids = [joint_index(robot, urdf_name) for _, urdf_name, _ in JOINT_MAPPING]
        logical_to_urdf = {logical: urdf for urdf, logical in URDF_TO_LOGICAL_JOINT.items()}
        finger_joint_ids = {
            logical: joint_index(robot, logical_to_urdf[logical])
            for logical in finger_joint_angles_rad(0.0)
        }
        wrist_joint = joint_index(robot, "jLeftWrist_rotation")
        for index in range(p.getNumJoints(robot)):
            p.setJointMotorControl2(robot, index, p.POSITION_CONTROL, force=0.0)
        # The four-column trajectory has no wrist channel. Hold the forearm at
        # zero so the hand remains aligned throughout playback.
        p.setJointMotorControl2(
            robot,
            wrist_joint,
            p.POSITION_CONTROL,
            targetPosition=0.0,
            force=10.0,
            maxVelocity=math.radians(
                HARDWARE_JOINT_LIMITS_DEG["lower_arm_rotation"].speed_positive
            ),
        )

        print("Playing:")
        for logical, urdf_name, sign in JOINT_MAPPING:
            print(f"  {logical} -> {urdf_name} (sign {sign:+.0f})")
        while True:
            grips = grip_trajectory if grip_trajectory is not None else repeat(None)
            for sample, step_time, grip_target in zip(
                trajectory,
                step_times,
                grips,
                strict=False,
            ):
                if not p.isConnected():
                    return
                p.setTimeStep(float(step_time))
                for column, joint in enumerate(joint_ids):
                    command = float(sample[column] * JOINT_MAPPING[column][2])
                    p.resetJointState(robot, joint, command)
                if grip_target is not None:
                    finger_targets = finger_joint_angles_rad(float(grip_target) * 1.5)
                    for logical, command in finger_targets.items():
                        p.resetJointState(robot, finger_joint_ids[logical], command)
                p.stepSimulation()
                if not args.headless:
                    time.sleep(float(step_time))
            if not args.loop:
                break
        print("Playback finished")
    finally:
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    with contextlib.suppress(KeyboardInterrupt):
        main()
