# Christian, Majd
"""Load Oscar Ågren's four-joint DMP trajectories or fit one from angles."""

from __future__ import annotations

import warnings
from pathlib import Path
from typing import Literal

import numpy as np

from aurora.json_utils import read_json_object
from aurora.simulation.dmp.dmp import fit, rollout_simple


def _prefix(trial_dir: Path) -> str:
    """Return Oscar's optional subject/motion/trial filename prefix."""
    try:
        subject = int(trial_dir.parent.parent.name.removeprefix("subject_"))
        trial = int(trial_dir.name.removeprefix("trial_"))
    except ValueError:
        return ""
    motion = trial_dir.parent.name[:1].upper() or "X"
    return f"{subject:02d}{motion}{trial:03d}_"


def _first_existing(trial_dir: Path, names: list[str]) -> Path | None:
    """Return the first prefixed or plain candidate file that exists."""
    prefix = _prefix(trial_dir)
    for name in names:
        for candidate in (trial_dir / f"{prefix}{name}", trial_dir / name):
            if candidate.exists():
                return candidate
    return None


def _validate(q_rad: np.ndarray, dt: float) -> np.ndarray:
    """Validate a four-joint trajectory and its sample interval."""
    q = np.asarray(q_rad, dtype=float)
    if q.ndim != 2 or q.shape[0] < 2 or q.shape[1] != 4:
        raise ValueError(f"Expected trajectory shape (T>=2, 4), got {q.shape}")
    if not np.all(np.isfinite(q)):
        raise ValueError("Trajectory contains NaN or infinity")
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError(f"Expected a finite positive timestep, got {dt}")
    return q


def load_angles_demo(
    trial_dir: Path, source: Literal["auto", "raw", "clean"] = "auto"
) -> np.ndarray:
    """Load elbow plus three shoulder angles as a `(T, 4)` radian array."""
    return _load_angles_demo(trial_dir, source)[0]


def _load_angles_demo(trial_dir: Path, source: str) -> tuple[np.ndarray, float | None]:
    names = {
        "auto": ["angles.npz", "angles_raw.npz", "angles_clean.npz"],
        "raw": ["angles_raw.npz", "angles.npz"],
        "clean": ["angles_clean.npz", "angles.npz"],
    }
    if source not in names:
        raise ValueError(f"Unknown angles source: {source}")
    path = _first_existing(trial_dir, names[source])
    if path is None:
        raise FileNotFoundError(f"No angles NPZ found in {trial_dir}")

    with np.load(path, allow_pickle=False) as data:
        times = np.asarray(data["time_s"], dtype=float) if "time_s" in data else None
        if "elbow_rad" in data and "shoulder_rad" in data:
            elbow, shoulder = data["elbow_rad"], data["shoulder_rad"]
        elif "elbow_deg" in data and "shoulder_deg" in data:
            elbow = np.deg2rad(data["elbow_deg"])
            shoulder = np.deg2rad(data["shoulder_deg"])
        else:
            raise KeyError(f"Unexpected angle keys in {path}: {list(data.keys())}")

    q_demo = np.column_stack([elbow, shoulder])
    if q_demo.ndim != 2 or q_demo.shape[1] != 4:
        raise ValueError(f"Expected four angle columns, got {q_demo.shape}")
    duration = None
    if times is not None:
        if times.shape != (len(q_demo),) or len(times) < 2 or not np.isfinite(times).all():
            raise ValueError(f"Invalid timestamps in {path}")
        intervals = np.diff(times)
        if np.any(intervals <= 0) or not np.allclose(intervals, intervals[0], rtol=1e-6, atol=1e-9):
            raise ValueError(f"Expected uniformly spaced timestamps in {path}")
        # Never shorten a timed movement by dropping invalid samples.
        _validate(q_demo, float(intervals[0]))
        duration = float(times[-1] - times[0])
    # Sensor dropouts in the inherited recordings appear as non-finite rows.
    valid = np.all(np.isfinite(q_demo), axis=1)
    if not np.all(valid):
        warnings.warn(
            f"Removed {np.count_nonzero(~valid)} invalid angle rows from {path}",
            stacklevel=2,
        )
    q_demo = q_demo[valid]
    if len(q_demo) < 10:
        raise ValueError(f"Not enough valid angle samples: {q_demo.shape}")
    return q_demo, duration


def resolve_saved_dmp_rollout_path(
    trial_dir: Path, rollout_source: Literal["clean", "raw"] = "clean"
) -> Path | None:
    """Resolve the preferred saved rollout, falling back to the other variant."""
    other = "raw" if rollout_source == "clean" else "clean"
    return _first_existing(
        trial_dir,
        [f"dmp_rollout_{rollout_source}.npz", f"dmp_rollout_{other}.npz"],
    )


def load_dmp_signals(
    trial_dir: Path,
    *,
    rollout_source: Literal["clean", "raw"] = "clean",
) -> dict[str, np.ndarray]:
    """Load optional normalized EMG and grip trajectories from a saved rollout."""
    path = resolve_saved_dmp_rollout_path(trial_dir, rollout_source)
    if path is None:
        return {}
    with np.load(path, allow_pickle=False) as data:
        present = {name for name in ("emg_activation", "grip_target") if name in data}
        if not present:
            return {}
        if present != {"emg_activation", "grip_target"}:
            raise KeyError(f"Saved DMP signals are incomplete in {path}: {sorted(present)}")
        sample_count = len(data["q_gen_rad"]) if "q_gen_rad" in data else None
        result = {
            name: np.asarray(data[name], dtype=float).copy()
            for name in ("emg_activation", "grip_target")
        }
    for name, values in result.items():
        if values.ndim != 1 or (sample_count is not None and len(values) != sample_count):
            raise ValueError(f"{name} must have one value per DMP sample in {path}")
        if not np.all(np.isfinite(values)) or not np.all((values >= 0) & (values <= 1)):
            raise ValueError(f"{name} must contain only normalized values between 0 and 1")
        values.setflags(write=False)
    return result


def load_dmp_trajectory(
    trial_dir: Path,
    *,
    prefer_saved_rollout: bool = True,
    rollout_source: Literal["clean", "raw"] = "clean",
) -> tuple[np.ndarray, float]:
    """Load a saved rollout or fit angles using explicit timing when available."""
    path = resolve_saved_dmp_rollout_path(trial_dir, rollout_source)
    if prefer_saved_rollout and path is not None:
        with np.load(path, allow_pickle=False) as data:
            if "q_gen_rad" not in data or "dt" not in data:
                raise KeyError(f"Unexpected rollout keys in {path}: {list(data.keys())}")
            q_gen = np.asarray(data["q_gen_rad"], dtype=float)
            dt_values = np.asarray(data["dt"], dtype=float)
        if dt_values.size != 1:
            raise ValueError(f"Expected one timestep in {path}, got {dt_values.shape}")
        dt = float(dt_values.reshape(-1)[0])
        return _validate(q_gen, dt), dt

    q_demo, duration = _load_angles_demo(trial_dir, rollout_source)
    timing = trial_dir / "timing.json"
    tau = float(read_json_object(timing)["duration_seconds"]) if timing.is_file() else (duration if duration is not None else 1.0)
    if not np.isfinite(tau) or tau <= 0:
        raise ValueError("Trajectory duration must be finite and positive")
    dt = tau / (len(q_demo) - 1)
    model = fit(
        [q_demo],
        tau=tau,
        dt=dt,
        n_basis_functions=15,
        alpha_canonical=4.0,
        alpha_transformation=25.0,
        beta_transformation=6.25,
    )
    q_gen = rollout_simple(model, q_demo[0], q_demo[-1], tau=tau, dt=dt)
    return _validate(q_gen, dt), dt
