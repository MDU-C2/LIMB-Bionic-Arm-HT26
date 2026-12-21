# Majd
"""Run offline fusion on one saved preprocessing export."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

from aurora.json_utils import read_json_object, write_json
from aurora.preprocessing.load_preprocessed import EXPORT_FILENAME, PreprocessedTrial

from .filter_replay import export_filters
from .grip import FEATURES, GripConfig, GripHistory, GripPredictor, iter_frames


def export_grip(trial, destination, model):
    predictor = GripPredictor(model) if model else None
    config = predictor.config if predictor else GripConfig()
    history = None if predictor else GripHistory(config.steps)
    frames = ready = 0
    with (destination / "grip.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s", *FEATURES, "sequence_ready", "phase", "confidence"])
        for frame in iter_frames(trial.iter_events(), config):
            if predictor:
                phase, confidence = predictor.predict(frame)
                available = phase is not None
            else:
                phase = confidence = None
                available = history.push(frame) is not None
            values = [v if math.isfinite(v) else None for v in frame.values]
            writer.writerow([frame.time_s, *values, int(available), phase, confidence])
            frames += 1
            ready += available
    if not frames:
        raise ValueError("No complete time windows in this trial")
    return {"frames": frames, "ready_sequences": ready, "model": model.name if model else None}


def package_v11(source, destination, metadata, updates):
    """Keep camera observations and both original IMU streams for V11 eligibility checks."""
    from aurora.simulation.dmp.v11_data import inspect_processed_archive

    subject, trial = metadata.get("subject"), metadata.get("trial")
    if not all(
        isinstance(part, str)
        and part
        and part not in {".", ".."}
        and Path(part).name == part
        and "/" not in part
        and chr(92) not in part
        for part in (subject, trial)
    ) or not trial.startswith("T"):
        return "Skipped archive. Need subject and T-number trial in summary.json."
    if not all(updates.get(key) for key in ("0", "1")):
        return "Skipped archive. V11 needs both IMUs."
    archive = destination / "processed.zip"
    with ZipFile(archive, "x", ZIP_DEFLATED) as dataset:
        for path in (
            source / "summary.json",
            destination / "fused_state.csv",
            source / "imu_sensor_0_processed.csv",
            source / "imu_sensor_1_processed.csv",
        ):
            dataset.write(path, f"processed/{subject}/{trial}/{path.name}")
    _, manifest = inspect_processed_archive(archive)
    return manifest[0].reason


def run(source: Path, output: Path, analysis: str, model: Path | None = None):
    source, output = source.resolve(), output.resolve()
    if not source.is_dir():
        raise ValueError("Select the folder saved by Preprocess saved trial")
    if output.exists() or output.is_relative_to(source):
        raise ValueError("Choose a new output folder outside the input trial")
    if model is not None and analysis != "grip":
        raise ValueError("A model is only used for grip analysis")
    summary_path = source / "summary.json"
    metadata = read_json_object(summary_path) if summary_path.is_file() else {}
    trial = PreprocessedTrial(source / EXPORT_FILENAME, metadata)
    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        destination = Path(temp) / "result"
        destination.mkdir()
        if analysis == "arm":
            # Import SciPy only on the arm path. Some Windows builds conflict with PyTorch.
            from .trajectory import export_arm

            summary = export_arm(trial, destination)
        elif analysis == "grip":
            summary = export_grip(trial, destination, model)
        elif analysis == "filters":
            summary = export_filters(source, destination)
            summary["v11"] = package_v11(source, destination, metadata, summary["imu_updates"])
        else:
            raise ValueError("Unknown offline analysis")
        summary.update(
            analysis=analysis, subject=metadata.get("subject"), trial=metadata.get("trial")
        )
        write_json(destination / "fusion_summary.json", summary)
        destination.rename(output)
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", type=Path, required=True)
    parser.add_argument("--analysis", choices=("arm", "grip", "filters"), required=True)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        summary = run(args.trial, args.output, args.analysis, args.model)
    except (OSError, ValueError, KeyError, TypeError, ImportError, RuntimeError) as error:
        parser.exit(1, f"Offline fusion failed: {error}\\n")
    print(f"Saved offline {args.analysis} results to {args.output}")
    if args.analysis == "arm":
        playable = [s["playback"] for s in summary["segments"] if s["playback"]]
        print("Calibrated on this trial for simulation preview only.")
        print("Play DMP trajectory folders:", ", ".join(playable) or "No playable segments")
    elif args.analysis == "filters":
        print("V11:", summary["v11"])
        print(summary["coordinate_alignment_warning"])
    else:
        print("Complete grip sequences:", summary["ready_sequences"])
        if not args.model:
            print("Features only. No grip checkpoint selected.")


if __name__ == "__main__":
    main()
