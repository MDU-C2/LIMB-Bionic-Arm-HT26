"""Create a reproducible V7/V8 natural-motion comparison from saved artifacts."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from aurora.simulation.dmp.cup_transfer import (
    CHANNELS,
    _SceneKinematics,
    load_phase_model_timed_trajectory,
)
from aurora.simulation.dmp.multidem import inspect_processed_archive


def _reversals(values: np.ndarray) -> dict[str, int]:
    velocity = np.gradient(values, axis=0)
    result = []
    for column in range(values.shape[1]):
        signal = velocity[:, column]
        active = signal[np.abs(signal) > 0.05 * np.max(np.abs(signal))]
        result.append(int(np.count_nonzero(np.diff(np.sign(active)))))
    return dict(zip(CHANNELS, result, strict=True))


def _scalar_reversals(values: np.ndarray) -> int:
    velocity = np.gradient(values)
    active = velocity[np.abs(velocity) > 0.05 * np.max(np.abs(velocity))]
    return int(np.count_nonzero(np.diff(np.sign(active))))


def compare(dataset: Path, v7: Path, v8: Path, output: Path) -> dict[str, object]:
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    output.mkdir(parents=True, exist_ok=True)
    v7_results = json.loads((v7.parent / "results.json").read_text(encoding="utf-8"))
    v8_results = json.loads((v8.parent / "results.json").read_text(encoding="utf-8"))
    with np.load(v8, allow_pickle=False) as model:
        aligned = np.asarray(model["canonical_reference_rad"])
    source = v8_results["training"]["canonical_endpoint_source"]
    demos, _ = inspect_processed_archive(dataset, sample_count=len(aligned))
    raw = next(
        demo.trajectory_rad
        for demo in demos
        if demo.participant == source["participant"] and demo.session == source["session"]
    )
    rollout7, time7, _ = load_phase_model_timed_trajectory(v7, condition_boundaries=False)
    rollout8, time8, _ = load_phase_model_timed_trajectory(v8, condition_boundaries=False)

    diagnostics = {}
    actual_paths = {}
    kinematics = _SceneKinematics()
    try:
        end_effector = {
            "recorded_raw": kinematics.positions(raw),
            "recorded_aligned": kinematics.positions(aligned),
            "v7_dmp": kinematics.positions(rollout7),
            "v8_dmp": kinematics.positions(rollout8),
        }
        for name, directory, filename in (
            ("v7", v7.parent, "playback_diagnostics_faster"),
            ("v8", v8.parent, "motion_only_diagnostics"),
        ):
            report = json.loads((directory / f"{filename}.json").read_text())
            trace = np.load(directory / f"{filename}.npz")
            diagnostics[name] = report
            actual_paths[name] = kinematics.actuator_positions(trace["actual_actuator_rad"])
    finally:
        kinematics.close()

    progress = np.linspace(0.0, 1.0, len(aligned))
    figure, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for column, axis in enumerate(axes):
        axis.plot(progress, np.degrees(raw[:, column]), color="0.75", label="recorded raw")
        axis.plot(progress, np.degrees(aligned[:, column]), color="black", label="recorded aligned")
        axis.plot(progress, np.degrees(rollout7[:, column]), label="V7 DMP")
        axis.plot(progress, np.degrees(rollout8[:, column]), label="V8 DMP")
        axis.set_ylabel(CHANNELS[column].replace("_", " ") + " (deg)")
        axis.grid(alpha=0.25)
    axes[0].legend(ncol=2)
    axes[-1].set_xlabel("normalized movement progress")
    figure.tight_layout()
    figure.savefig(output / "v7_v8_joint_trajectories.png", dpi=160)
    plt.close(figure)

    figure = plt.figure(figsize=(8, 7))
    axis = figure.add_subplot(111, projection="3d")
    for name, values in end_effector.items():
        axis.plot(*values.T, label=name.replace("_", " "))
    for name, values in actual_paths.items():
        stride = max(1, len(values) // 500)
        axis.plot(*values[::stride].T, linestyle="--", label=f"{name} PyBullet actual")
    axis.set(xlabel="world x (m)", ylabel="world y (m)", zlabel="world z (m)")
    axis.legend(fontsize=8)
    figure.tight_layout()
    figure.savefig(output / "v7_v8_end_effector_paths.png", dpi=160)
    plt.close(figure)

    result = {
        "dataset_modified": False,
        "spatial_correction": False,
        "independent_test": {
            "v7": v7_results["test_evaluation"]["natural_phase_dmp"],
            "v8": v8_results["test_evaluation"]["natural_phase_dmp"],
        },
        "direction_reversals_above_5_percent_velocity": {
            "recorded_raw": _reversals(raw),
            "recorded_aligned": _reversals(aligned),
            "v7_dmp": _reversals(rollout7),
            "v8_dmp": _reversals(rollout8),
        },
        "end_effector_vertical_reversals_above_5_percent_velocity": {
            **{
                name: _scalar_reversals(values[:, 2])
                for name, values in end_effector.items()
            },
            **{
                f"{name}_pybullet_actual": _scalar_reversals(values[:, 2])
                for name, values in actual_paths.items()
            },
        },
        "motion_only_playback": {
            name: {
                key: diagnostics[name][key]
                for key in (
                    "constraint_safe_duration_s",
                    "command_actual_rmse_deg",
                    "maximum_tracking_error_deg",
                    "joint_limit_violations",
                    "clipped_values",
                )
            }
            for name in ("v7", "v8")
        },
    }
    (output / "v7_v8_comparison.json").write_text(
        json.dumps(result, indent=2), encoding="utf-8"
    )
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=Path(r"D:\processed.zip"))
    parser.add_argument("--v7", type=Path, required=True)
    parser.add_argument("--v8", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    compare(args.dataset, args.v7, args.v8, args.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
