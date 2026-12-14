"""Compare camera and fused DMP trajectories on the simulated robot."""

import argparse
import csv
import math
from pathlib import Path

import numpy as np
import pybullet as p
from matplotlib.figure import Figure

from aurora.simulation.dmp.trajectory_io import load_angles_demo, load_dmp_trajectory
from aurora.simulation.model.joint_limits import clamp_dmp_vector
from aurora.simulation.model.robot_model import JOINT_MAPPING, joint_index, load_left_arm


def wrist_track(robot, joints, wrist, angles):
    points = []
    for sample in clamp_dmp_vector(angles):
        for joint, angle, (_, _, sign) in zip(joints, sample, JOINT_MAPPING, strict=True):
            p.resetJointState(robot, joint, float(angle * sign))
        state = p.getLinkState(robot, wrist, computeForwardKinematics=True)
        points.append(state[4])
    return np.asarray(points)


def compare_segments(root, output):
    connection = p.connect(p.DIRECT)
    if connection < 0:
        raise RuntimeError("Could not connect to PyBullet")
    try:
        robot = load_left_arm(
            base_position=(0, 0, 0),
            base_orientation=p.getQuaternionFromEuler((math.pi / 2, 0, math.pi / 2)),
        )
        joints = [joint_index(robot, name) for _, name, _ in JOINT_MAPPING]
        wrist = joint_index(robot, "jLeftWrist_rotation")
        for segment in sorted(root.glob("segment_*")):
            tracks = {}
            for source in ("camera", "fused"):
                folder = segment / source
                demo = load_angles_demo(folder)
                rollout, dt = load_dmp_trajectory(folder)
                with np.load(folder / "angles.npz", allow_pickle=False) as data:
                    time = data["time_s"]
                if len(demo) != len(rollout) or not np.allclose(np.diff(time), dt):
                    raise ValueError(f"{folder} has mismatched demonstration and rollout timing")
                tracks[source] = (time, wrist_track(robot, joints, wrist, demo),
                                  wrist_track(robot, joints, wrist, rollout))
            yield write_comparison(output, segment.name, tracks)
    finally:
        p.disconnect(connection)


def write_comparison(output, name, tracks):
    times, camera_demo, camera_rollout = tracks["camera"]
    fused_times, fused_demo, fused_rollout = tracks["fused"]
    if not np.array_equal(times, fused_times):
        raise ValueError(f"{name} has different camera and fused time grids")
    output.mkdir(parents=True, exist_ok=True)
    paths = (camera_demo, fused_demo, camera_rollout, fused_rollout)
    columns = ("camera_demo", "fused_demo", "camera_dmp", "fused_dmp")
    with (output / f"{name}_wrist.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["trial_time_s", *(f"{source}_{axis}_m" for source in columns for axis in "xyz")])
        writer.writerows(np.column_stack((times, *paths)))

    fig = Figure(figsize=(12, 6), layout="constrained")
    arm = fig.add_subplot(121, projection="3d")
    error = fig.add_subplot(122)
    for label, path, color, style in zip(
        ("Camera demonstration", "Fused demonstration", "Camera DMP", "Fused DMP"),
        paths, ("tab:blue", "tab:green", "tab:blue", "tab:green"), ("--", "--", "-", "-"),
        strict=True,
    ):
        arm.plot(*path.T, linestyle=style, color=color, label=label)
    all_points = np.concatenate(paths)
    arm.set_box_aspect(np.maximum(np.ptp(all_points, axis=0), 0.02))
    arm.set(xlabel="Robot X (m)", ylabel="Robot Y (m)", zlabel="Robot Z (m)")
    arm.legend(fontsize=8)
    results = []
    for label, rollout, demo, color in zip(
        ("Camera DMP", "Fused DMP"), (camera_rollout, fused_rollout),
        (camera_demo, fused_demo), ("tab:blue", "tab:green"), strict=True,
    ):
        offset = 100 * np.linalg.norm(rollout - camera_demo, axis=1)
        own_offset = 100 * np.linalg.norm(rollout - demo, axis=1)
        error.plot(times, offset, color=color, label=label)
        results.append((label, float(np.sqrt(np.mean(offset**2))), float(np.sqrt(np.mean(own_offset**2)))))
    error.set(xlabel="Original trial time (s)", ylabel="Distance to camera demonstration (cm)")
    error.grid(alpha=0.25)
    error.legend()
    fig.suptitle(f"{name} | Simulated robot wrist")
    fig.savefig(output / f"{name}_comparison.png", dpi=160)
    return name, results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("angles_root", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        results = list(compare_segments(args.angles_root, args.output))
        if not results:
            raise ValueError("No segment folders found")
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    for segment, scores in results:
        for label, camera_rmse, own_rmse in scores:
            print(f"{segment} {label}: {camera_rmse:.2f} cm vs camera, {own_rmse:.2f} cm vs own demo")


if __name__ == "__main__":
    main()
