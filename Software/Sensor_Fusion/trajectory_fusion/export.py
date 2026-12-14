"""Export an EKF trajectory with timed events and uniformly sampled segments."""

import argparse
import csv
import json
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from ..load_preprocessed import find_trials, load_trial, resolve_processed_root
from .calibration import JOINTS, MAX_CAMERA_GAP_S, preview_calibration
from .event_replay import DEFAULT_EKF_SETTINGS, estimate_trial


POSITION_COLUMNS = [f"fused_{joint}_{axis}_m" for joint in JOINTS for axis in "xyz"]
SAMPLE_RATE_HZ = 30


def valid_segments(events_path):
    with events_path.open(encoding="utf-8", newline="") as file:
        samples = []
        for row in csv.DictReader(file):
            time = float(row["time_s"])
            valid = row["valid"] == "1"
            if samples and (not valid or time - samples[-1][0] > MAX_CAMERA_GAP_S):
                yield np.asarray(samples)
                samples = []
            if valid:
                sample = [time, *(float(row[key]) for key in POSITION_COLUMNS)]
                if samples and samples[-1][0] == time:
                    samples[-1] = sample
                else:
                    samples.append(sample)
        if samples:
            yield np.asarray(samples)


def write_uniform(events_path, output):
    segments = []
    with output.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["segment", "time_s", *POSITION_COLUMNS])
        for samples in valid_segments(events_path):
            if len(samples) < 2:
                continue
            start, end = samples[[0, -1], 0]
            count = max(2, round((end - start) * SAMPLE_RATE_HZ) + 1)
            grid = np.linspace(start, end, count)
            points = np.column_stack([np.interp(grid, samples[:, 0], column)
                                      for column in samples[:, 1:].T])
            index = len(segments) + 1
            writer.writerows((index, time, *point) for time, point in zip(grid, points, strict=True))
            segments.append({"segment": index, "start_s": float(start), "end_s": float(end),
                             "samples": count, "dt_s": float((end - start) / (count - 1))})
    return segments


def export_trial(subject, trial_id, processed_root, output_root, trials, *, reference_status=None):
    trial = load_trial(subject, trial_id, processed_root=processed_root)
    name = trial.events_path.parent.name
    fit, upper = preview_calibration(subject, name, trials, processed_root)
    self_calibration = fit == [name]
    parent = output_root / subject / name
    parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".export-", dir=parent) as staging:
        export = Path(staging) / "trajectory"
        events = export / "trajectory_events.csv"
        counts = estimate_trial(
            subject, name, fit, upper, events, processed_root=processed_root,
            ekf_settings=DEFAULT_EKF_SETTINGS, ekf_swing_gain=0.5,
            allow_preview_self_calibration=self_calibration,
        )
        segments = write_uniform(events, export / "trajectory_uniform.csv")
        if not segments:
            raise ValueError(f"{subject}/{name} has no usable trajectory segment")
        summary = {
            "subject": subject,
            "trial": name,
            "reference_status": reference_status,
            "coordinate_frame": "camera_xyz_m",
            "calibration": {"forearm_and_lengths": fit, "upper_arm": upper or fit,
                            "uses_selected_trial": self_calibration},
            "ekf": {**DEFAULT_EKF_SETTINGS, "anchor_shoulder": True, "swing_gain": 0.5},
            "updates": counts,
            "target_sample_rate_hz": SAMPLE_RATE_HZ,
            "segments": segments,
        }
        (export / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        destination = parent / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        export.rename(destination)
    return destination, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("subject")
    parser.add_argument("trials", nargs="+")
    parser.add_argument("--processed-root", type=Path)
    parser.add_argument("--output", type=Path, default=Path("outputs/Trajectory_estimation"))
    parser.add_argument("--reference-status", choices=("documented", "needs_review"))
    args = parser.parse_args()
    root = resolve_processed_root(args.processed_root)
    available = find_trials(root).get(args.subject, [])
    failures = 0
    for trial_id in args.trials:
        try:
            destination, summary = export_trial(
                args.subject, trial_id, root, args.output, available, reference_status=args.reference_status,
            )
        except (OSError, ValueError, KeyError) as error:
            failures += 1
            print(f"{trial_id}: {error}")
        else:
            print(f"{trial_id}: {len(summary['segments'])} segment(s) -> {destination}")
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
