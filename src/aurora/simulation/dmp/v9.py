"""Train and evaluate the continuous, absolute-forcing Natural Motion V9 DMP."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from aurora.simulation.dmp.cup_transfer import PHASES, _SceneKinematics, identify_phase_boundaries
from aurora.simulation.dmp.dmp import DMPModel, rollout_stateful
from aurora.simulation.dmp.multidem import (
    ALPHA_CANONICAL,
    ALPHA_TRANSFORMATION,
    BETA_TRANSFORMATION,
    CANDIDATE_BASIS,
    CHANNELS,
    Demonstration,
    _fit_model,
    _jerk_rms,
    align_to_reference,
    inspect_processed_archive,
    participant_split,
    select_medoid,
)

RIDGES = (1e-2, 1.0, 100.0)
MODEL_KIND = "global_absolute_v9"


def global_align(
    demos: list[Demonstration], reference: np.ndarray, scale: np.ndarray
) -> list[np.ndarray]:
    """One constrained monotone warp per complete movement; no phase resets."""
    return align_to_reference(
        [demo.trajectory_rad for demo in demos], reference, scale, slope_constrained=True
    )


def aggregate_trajectory(aligned: list[np.ndarray]) -> np.ndarray:
    """Equal-contribution statistical representation used for forcing and endpoints."""
    return np.mean(np.stack(aligned), axis=0)


def fit_v9(reference: np.ndarray, tau: float, basis: int, ridge: float) -> DMPModel:
    return _fit_model(
        [reference], tau=tau, basis=basis, ridge=ridge,
        derivative_method="savgol", spatial_scale_mode="absolute"
    )


def rollout_v9(model: DMPModel, reference: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    return rollout_stateful(
        model, reference[0], reference[-1], model.tau,
        model.tau / (len(reference) - 1), integration_substeps=8
    )


def _shape_correlation(prediction: np.ndarray, target: np.ndarray) -> float:
    values = []
    for column in range(prediction.shape[1]):
        a = prediction[:, column] - np.mean(prediction[:, column])
        b = target[:, column] - np.mean(target[:, column])
        denominator = float(np.linalg.norm(a) * np.linalg.norm(b))
        values.append(float(a @ b / denominator) if denominator > 1e-12 else 0.0)
    return float(np.mean(values))


def _boundary_acceleration_jump(trajectory: np.ndarray, duration: float, boundaries: np.ndarray) -> float:
    dt = duration / (len(trajectory) - 1)
    acceleration = np.gradient(np.gradient(trajectory, dt, axis=0), dt, axis=0)
    jumps = [np.linalg.norm(acceleration[i + 1] - acceleration[i - 1]) for i in boundaries[1:-1]]
    return float(np.degrees(np.mean(jumps)))


def _rotation_reversals(trajectory: np.ndarray, duration: float) -> int:
    velocity = np.degrees(np.gradient(trajectory[:, 3], duration / (len(trajectory) - 1)))
    active = velocity[np.abs(velocity) >= 5.0]
    return int(np.count_nonzero(np.sign(active[1:]) != np.sign(active[:-1]))) if len(active) > 1 else 0


def _phase_indices(demos: list[Demonstration]) -> np.ndarray:
    fractions = np.stack([
        identify_phase_boundaries(demo) / (len(demo.trajectory_rad) - 1) for demo in demos
    ])
    return np.rint(np.median(fractions, axis=0) * (len(demos[0].trajectory_rad) - 1)).astype(int)


def evaluate_prediction(
    prediction: np.ndarray,
    duration: float,
    targets: list[np.ndarray],
    target_demos: list[Demonstration],
    boundaries: np.ndarray,
) -> dict[str, float | int]:
    errors, cart_errors, correlations = [], [], []
    kinematics = _SceneKinematics()
    try:
        for target in targets:
            shifted = prediction - prediction[0] + target[0]
            errors.append((shifted - shifted[0]) - (target - target[0]))
            correlations.append(_shape_correlation(shifted, target))
            cart_errors.append(kinematics.positions(shifted) - kinematics.positions(target))
    finally:
        kinematics.close()
    joint = np.concatenate(errors)
    cart = np.concatenate(cart_errors)
    return {
        "joint_rmse_deg": float(np.degrees(np.sqrt(np.mean(joint ** 2)))),
        "cartesian_rmse_m": float(np.sqrt(np.mean(np.sum(cart ** 2, axis=1)))),
        "shape_correlation": float(np.mean(correlations)),
        "jerk_rms_rad_s3": _jerk_rms(prediction, duration),
        "phase_boundary_acceleration_jump_deg_s2": _boundary_acceleration_jump(prediction, duration, boundaries),
        "shoulder_rotation_reversals_over_5_deg_s": _rotation_reversals(prediction, duration),
        "execution_time_s": float(duration),
        "evaluated_recordings": len(target_demos),
    }


def _legacy_prediction(path: Path) -> tuple[np.ndarray, float, np.ndarray]:
    from aurora.simulation.dmp.cup_transfer import load_phase_model_timed_trajectory
    trajectory, timestamps, _ = load_phase_model_timed_trajectory(path, condition_boundaries=False)
    boundaries = np.linspace(0, len(trajectory) - 1, 6).round().astype(int)
    return trajectory, float(timestamps[-1]), boundaries


def train_and_evaluate(dataset: Path, output: Path, seed: int = 2026) -> dict[str, object]:
    demos, manifest = inspect_processed_archive(dataset, sample_count=201)
    split = participant_split(demos, seed=seed)
    groups = {name: [demo for demo in demos if split[demo.participant] == name]
              for name in ("train", "validation", "test")}

    train_values = [demo.trajectory_rad for demo in groups["train"]]
    medoid = train_values[select_medoid(train_values)]
    scale = np.maximum(np.ptp(np.stack(train_values), axis=(0, 1)), np.radians(5.0))
    aligned = {name: global_align(items, medoid, scale) for name, items in groups.items()}
    train_reference = aggregate_trajectory(aligned["train"])
    train_tau = float(np.median([demo.duration_s for demo in groups["train"]]))

    selection = []
    for basis in CANDIDATE_BASIS:
        for ridge in RIDGES:
            model = fit_v9(train_reference, train_tau, basis, ridge)
            prediction, _, _ = rollout_v9(model, train_reference)
            metrics = evaluate_prediction(
                prediction, train_tau, aligned["validation"], groups["validation"],
                _phase_indices(groups["train"]),
            )
            selection.append({"basis": basis, "ridge": ridge, **metrics})
    best_rmse = min(float(row["joint_rmse_deg"]) for row in selection)
    eligible = [row for row in selection if float(row["joint_rmse_deg"]) <= best_rmse * 1.01]
    chosen = min(eligible, key=lambda row: (float(row["jerk_rms_rad_s3"]), int(row["basis"])))

    test_model = fit_v9(train_reference, train_tau, int(chosen["basis"]), float(chosen["ridge"]))
    test_prediction, _, _ = rollout_v9(test_model, train_reference)
    test_boundaries = _phase_indices(groups["train"])
    comparison: dict[str, object] = {
        "V9": evaluate_prediction(test_prediction, train_tau, aligned["test"], groups["test"], test_boundaries)
    }
    legacy = {
        "V7": Path("artifacts/dmp_natural_motion_v7/model.npz"),
        "V8": Path("artifacts/dmp_natural_motion_v8_final/model.npz"),
    }
    for name, path in legacy.items():
        prediction, duration, boundaries = _legacy_prediction(path)
        comparison[name] = evaluate_prediction(
            prediction, duration, aligned["test"], groups["test"], boundaries
        )

    # Held-out evaluation is complete. Deployment uses every eligible demonstration.
    all_aligned = global_align(demos, medoid, scale)
    final_reference = aggregate_trajectory(all_aligned)
    final_tau = float(np.median([demo.duration_s for demo in demos]))
    final_model = fit_v9(final_reference, final_tau, int(chosen["basis"]), float(chosen["ridge"]))
    final_prediction, final_velocity, final_acceleration = rollout_v9(final_model, final_reference)
    final_boundaries = _phase_indices(demos)

    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        output / "model.npz", model_kind=np.asarray(MODEL_KIND), channels=np.asarray(CHANNELS),
        phase_names=np.asarray(PHASES), phase_boundaries=final_boundaries,
        weights=final_model.weights, centers=final_model.centers, widths=final_model.widths,
        alpha_canonical=final_model.alpha_canonical,
        alpha_transformation=final_model.alpha_transformation,
        beta_transformation=final_model.beta_transformation, tau=final_tau,
        sample_count=len(final_reference), spatial_scale_mode=np.asarray("absolute"),
        statistical_reference=np.asarray("pointwise_mean_all_eligible_globally_aligned"),
        reference_rad=final_reference, default_start_rad=final_reference[0],
        default_goal_rad=final_reference[-1], rollout_rad=final_prediction,
        rollout_velocity_rad_s=final_velocity, rollout_acceleration_rad_s2=final_acceleration,
        adaptive_time_scaling=np.asarray(True), integration_substeps=np.asarray(8),
    )
    results: dict[str, object] = {
        "model": "Natural Motion V9", "eligible_demonstrations": len(demos),
        "split_recordings": {name: len(items) for name, items in groups.items()},
        "split_participants": {name: len({d.participant for d in items}) for name, items in groups.items()},
        "selection_policy": "validation joint RMSE within 1% of best, then minimum jerk",
        "selected": {"basis": int(chosen["basis"]), "ridge": float(chosen["ridge"])},
        "validation_grid": selection, "independent_test_comparison": comparison,
        "deployment_duration_s": final_tau,
        "learned_behavior": "absolute-forcing DMP fit to the equal-contribution mean of globally aligned demonstrations",
        "engineered_corrections": [
            "single full-movement canonical phase and ODE",
            "slope-constrained global DTW using training-only reference and scale",
            "unscaled absolute forcing for fit and rollout",
            "forcing, start, and goal from one pointwise-mean representation",
        ],
        "limitations": [
            "camera-derived joint trajectories; camera-to-robot workspace registration unavailable",
            "phase labels are wrist-speed proxies, not measured object contact",
            "absolute forcing preserves the learned task but does not provide goal spatial generalization",
        ],
    }
    (output / "results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    (output / "manifest_summary.json").write_text(json.dumps({
        "accepted": len(demos), "rejected": len(manifest) - len(demos),
        "original_dataset_modified": False,
    }, indent=2), encoding="utf-8")
    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, default=Path(r"D:\processed.zip"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/dmp_natural_motion_v9"))
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args(argv)
    results = train_and_evaluate(args.dataset, args.output, args.seed)
    print(json.dumps({"selected": results["selected"], "test": results["independent_test_comparison"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
