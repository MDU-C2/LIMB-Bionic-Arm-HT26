# Jonas Gerne, Majd
"""AURORA offline preprocessing integration and preview.

Processes recorded camera observations and BLE samples in host monotonic time.
Per-subject calibration and physical clock alignment must be validated separately.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import asdict
from pathlib import Path

from aurora.preprocessing.filters import EMGConfig, EMGProcessor, IMUConfig, IMUProcessor
from aurora.preprocessing.reconstruct_timestamps import (
    ble_timestamp_diagnostics,
    common_sample_window_ns,
    describe_timestamps,
    fusion_duration_ns,
    get_trial_start,
    plot_samples,
    relative_seconds,
    sample_time_ns,
)
from aurora.preprocessing.sensor_state import CameraState
from aurora.preprocessing.vision import VisionConfig, VisionProcessor, index_camera_frames
from aurora.recording.common import DEFAULT_OUTPUT

try:
    import matplotlib.pyplot as plt
except ImportError:
    plt = None

RECORDINGS_DIR = DEFAULT_OUTPUT
PROCESSED_DIR = DEFAULT_OUTPUT.parent / "processed"

# Offline PREVIEW ONLY: not validated resting/immobile calibration intervals.
PREVIEW_CALIBRATION_S = 0.5

IMU_SENSOR_LABELS = {
    0: "Forearm/Wrist (IMU0)",
    1: "Upper Arm/Shoulder (IMU1)",
}
IMU_FOREARM_SENSOR_ID = 0
IMU_UPPER_ARM_SENSOR_ID = 1


def load_csv(path: Path) -> list[dict]:
    with path.open(newline="", encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def find_trials(recordings: Path | None = None) -> list[Path]:
    recordings = RECORDINGS_DIR if recordings is None else recordings
    if not recordings.exists():
        return []
    return sorted(
        (
            p.parent.parent
            for p in recordings.rglob("ble/emg.csv")
            if (p.parent / "imu.csv").is_file()
        ),
        key=str,
    )


def _select_trial(recordings: Path | None = None) -> Path | None:
    trials = find_trials(recordings)
    if not trials:
        print(f"No recordings found under {recordings or RECORDINGS_DIR}")
        return None
    subjects = sorted({p.parent.name for p in trials})
    print("\nSubjects:")
    for i, subject in enumerate(subjects, 1):
        print(f"{i}. {subject}")
    choice = input("Subject number (Enter to cancel): ").strip()
    if not choice:
        return None
    if not choice.isdigit() or not 1 <= int(choice) <= len(subjects):
        print("Invalid selection")
        return None
    subject_trials = [p for p in trials if p.parent.name == subjects[int(choice) - 1]]
    print("\nTrials:")
    for i, trial in enumerate(subject_trials, 1):
        print(f"{i}. {trial.name}")
    choice = input("Trial number (Enter to cancel): ").strip()
    if not choice:
        return None
    if not choice.isdigit() or not 1 <= int(choice) <= len(subject_trials):
        print("Invalid selection")
        return None
    return subject_trials[int(choice) - 1]


def _first_window(rows: list[dict], seconds: float) -> list[dict]:
    if not rows:
        return []
    t0 = sample_time_ns(rows[0])
    end = t0 + int(seconds * 1e9)
    window = []
    last = t0 - 1
    for row in rows:
        stamp = sample_time_ns(row)
        if stamp >= end:
            break
        if stamp > last:
            window.append(row)
            last = stamp
    return window


def process_emg(rows: list[dict], config: EMGConfig | None = None):
    """Use a provisional first-0.5s baseline only for preview; not for scientific labels."""
    processor = EMGProcessor(config)
    if not rows:
        return []
    calibration = _first_window(rows, PREVIEW_CALIBRATION_S)
    if calibration:
        processor.calibrate([float(r["value"]) for r in calibration])
    states = []
    for row in rows:
        state = processor.update(
            timestamp_ns=sample_time_ns(row),
            raw_adc=float(row["value"]),
        )
        original_stamp = row.get("original_synced_host_monotonic_ns")
        if original_stamp:
            state.original_timestamp_ns = int(original_stamp)
        states.append(state)
    return states


def process_imus(rows: list[dict], config: IMUConfig | None = None):
    """Process the two sensor IDs separately (0=forearm, 1=upper arm)."""
    by_sensor: dict[int, list[dict]] = {}
    for row in rows:
        by_sensor.setdefault(int(row["sensor"]), []).append(row)
    results = {}
    for sensor_id, sensor_rows in sorted(by_sensor.items()):
        processor = IMUProcessor(config)
        calibration = _first_window(sensor_rows, PREVIEW_CALIBRATION_S)
        if calibration:
            processor.calibrate(
                [(float(r["gyro_x"]), float(r["gyro_y"]), float(r["gyro_z"])) for r in calibration]
            )
        results[sensor_id] = [
            processor.update(
                timestamp_ns=sample_time_ns(r),
                accel=(float(r["accel_x"]), float(r["accel_y"]), float(r["accel_z"])),
                gyro=(float(r["gyro_x"]), float(r["gyro_y"]), float(r["gyro_z"])),
                gyro_saturated=r.get("gyro_saturated", "0") == "1",
            )
            for r in sensor_rows
        ]
    return by_sensor, results


def process_camera(path: Path, config: VisionConfig | None = None, *, diagnostics=None):
    if not path.exists():
        return None, []
    recording = json.loads(path.read_text(encoding="utf-8"))
    processor = VisionProcessor(config)
    # No fake open/closed grip reference: grip_closure stays None.
    states = processor.process_recording(recording)
    if diagnostics is not None:
        diagnostics.update(processor.recording_stats)
    return recording, states


def set_sample_times(emg_rows, imu_rows):
    """Use synchronized times, or preserve sample spacing on the device clock."""
    rows = emg_rows + imu_rows
    if not rows:
        raise ValueError("The trial has no EMG or IMU samples")
    if all(row.get("synced_host_monotonic_ns") for row in rows):
        clock = "synced_host_monotonic_ns"
        for row in rows:
            row["analysis_time_ns"] = int(row[clock])
        return clock
    if all(row.get("device_time") and row.get("host_monotonic_ns") for row in rows):
        # A receipt timestamp anchors each connection epoch on the host. Within
        # the epoch, retain the device's per-sample timing and packet gaps.
        origins = {}
        for row in rows:
            epoch = row.get("connection_generation") or "0"
            offset = int(row["host_monotonic_ns"]) - int(row["device_time"]) * 1000
            origins[epoch] = min(offset, origins.get(epoch, offset))
        for row in rows:
            epoch = row.get("connection_generation") or "0"
            row["analysis_time_ns"] = origins[epoch] + int(row["device_time"]) * 1000
        return "device_time_us_anchored_to_receipt"
    if any(not row.get("host_monotonic_ns") for row in rows):
        raise ValueError("The trial has no usable sample or receipt timestamps")
    stamps = [int(row["host_monotonic_ns"]) for row in emg_rows]
    if any(right <= left for left, right in zip(stamps, stamps[1:], strict=False)):
        raise ValueError(
            "EMG receipt times are shared by samples in each packet. Sample timestamps are required."
        )
    for row in rows:
        row["analysis_time_ns"] = int(row["host_monotonic_ns"])
    return "host_monotonic_ns"


def process_trial(
    trial: Path,
    save: bool = False,
    *,
    vision_config: VisionConfig | None = None,
    output_dir: Path | None = None,
    emg_imu_time_axis: str = "overlap",
):
    ble = trial / "ble"
    print(f"\nProcessing {trial.parent.name}/{trial.name}")
    trial_start_ns = get_trial_start(trial)
    emg_rows = load_csv(ble / "emg.csv")
    imu_rows = load_csv(ble / "imu.csv")
    clock = set_sample_times(emg_rows, imu_rows)
    for row in emg_rows + imu_rows:
        row["aligned_time_s"] = relative_seconds(sample_time_ns(row), trial_start_ns)
    emg_states = process_emg(emg_rows)
    imu_raw, imu_states = process_imus(imu_rows)
    config = vision_config or VisionConfig()
    camera_diagnostics = {}
    cam_recording, cam_states = process_camera(
        trial / "camera" / "pose.json",
        config,
        diagnostics=camera_diagnostics,
    )
    camera_diagnostics.update(
        describe_timestamps(
            [state.timestamp_ns for state in cam_states],
            trial_start_ns,
            config.max_tracking_gap_s,
        )
    )
    timing = {
        "emg": ble_timestamp_diagnostics(emg_rows, trial_start_ns, EMGConfig().max_sample_gap),
        "camera": camera_diagnostics,
    }
    for sid, rows in imu_raw.items():
        timing[f"imu_sensor_{sid}"] = ble_timestamp_diagnostics(
            rows,
            trial_start_ns,
            IMUConfig().max_sample_gap,
        )
    streams = [timing.get(name, {}) for name in ("emg", "imu_sensor_0", "imu_sensor_1", "camera")]
    common_window = None
    if all(stream.get("samples") for stream in streams):
        start = max(stream["first_s"] for stream in streams)
        end = min(stream["last_s"] for stream in streams)
        if end >= start:
            common_window = [start, end]

    results = {
        "trial": trial,
        "trial_start_ns": trial_start_ns,
        "time_column": clock,
        "emg_raw": emg_rows,
        "emg": emg_states,
        "imu_raw": imu_raw,
        "imu": imu_states,
        "camera_raw": cam_recording,
        "camera": cam_states,
        "vision_config": config,
        "timing": timing,
        "common_window_s": common_window,
        "emg_imu_time_axis": emg_imu_time_axis,
    }
    print(f"EMG: {len(emg_states)} samples")
    for sid, states in imu_states.items():
        print(f"IMU sensor={sid}: {len(states)} samples (0=forearm, 1=upper arm)")
    print(f"Vision: {len(cam_states)} observations")
    if cam_states:
        print(
            "Vision arm valid:",
            sum(x.arm.valid for x in cam_states),
            "| hand tracked:",
            sum(x.hand.tracking_valid for x in cam_states),
        )
        if cam_states[0].arm.shoulder_reference is None:
            if config.shoulder_mode == "limited":
                print(
                    "Vision shoulder reference unavailable. Shoulder position marked unavailable."
                )
            elif config.shoulder_mode == "fixed":
                print("Vision shoulder reference unavailable. Using original position filtering.")
    print("PREVIEW CALIBRATION: first 0.5s, unverified; no valid grip reference")
    for source, stats in timing.items():
        if stats["samples"]:
            print(
                f"{source}: {stats['first_s']:.3f} to {stats['last_s']:.3f} s | "
                f"{stats['duplicates']} duplicates, {stats['out_of_order']} backwards, "
                f"{stats['gaps_above_limit']} gaps"
            )
    if save:
        if output_dir is None:
            output_dir = PROCESSED_DIR / trial.relative_to(RECORDINGS_DIR)
        save_results(results, output_dir)
        print(f"Saved: {output_dir}")
    return results


def _json_value(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":")) if value is not None else ""


def save_states_csv(path: Path, states: list):
    if not states:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = [asdict(s) for s in states]
    columns = list(rows[0])
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    k: _json_value(v)
                    if isinstance(v, (dict, list, tuple))
                    else ("" if v is None else v)
                    for k, v in row.items()
                }
            )


def save_event_streams(results: dict, out_dir: Path) -> dict:
    """Export a trial-relative input stream alongside the complete event log."""
    streams = {
        "emg": results["emg"],
        **{f"imu_sensor_{sid}": states for sid, states in results["imu"].items()},
        "camera": results["camera"],
    }
    streams.setdefault("imu_sensor_0", [])
    streams.setdefault("imu_sensor_1", [])
    events = sorted(
        (
            (state.timestamp_ns, source, state)
            for source, states in streams.items()
            for state in states
        ),
        key=lambda event: event[0],
    )
    origin = results["trial_start_ns"]
    duration, duration_source = fusion_duration_ns(
        results["trial"], origin, events[-1][0] if events else origin
    )
    window_end = origin + duration
    valid_times = {source: [] for source in streams}
    counts = dict.fromkeys(streams, 0)
    filename = "fusion_events.jsonl"
    with (
        (out_dir / "preprocessing_events.jsonl").open("w", encoding="utf-8") as full,
        (out_dir / filename).open("w", encoding="utf-8") as fusion,
    ):
        for timestamp, source, state in events:
            event = {"timestamp_ns": timestamp, "source": source, "state": asdict(state)}
            full.write(json.dumps(event, allow_nan=False) + "\n")
            if not origin <= timestamp <= window_end:
                continue
            valid = (
                (state.arm.valid or state.hand.tracking_valid)
                if isinstance(state, CameraState)
                else state.valid
            )
            counts[source] += 1
            if valid:
                valid_times[source].append(timestamp)
            event.update(time_s=relative_seconds(timestamp, origin), valid=valid)
            fusion.write(json.dumps(event, allow_nan=False) + "\n")

    timing = results.get("timing", {})
    limits = {
        "emg": EMGConfig().max_sample_gap,
        "camera": results.get("vision_config", VisionConfig()).max_tracking_gap_s,
    }
    coverage = {}
    for source, timestamps in valid_times.items():
        limit = limits.get(source, IMUConfig().max_sample_gap)
        stats = describe_timestamps(timestamps, origin, limit)
        coverage[source] = {
            "events_in_window": counts[source],
            "valid_samples": stats["samples"],
            "first_valid_s": stats["first_s"],
            "last_valid_s": stats["last_s"],
            "gaps_above_limit": stats["gaps_above_limit"],
            "largest_gap_s": stats["largest_gap_s"],
            "gap_limit_s": stats["gap_limit_s"],
            "median_receipt_minus_sample_s": timing.get(source, {}).get(
                "median_receipt_minus_sample_s"
            ),
        }
    return {
        "events_file": filename,
        "window_s": [0.0, duration / 1e9],
        "window_source": duration_source,
        "physical_sync_verified": False,
        "streams": coverage,
    }


def save_results(results: dict, out_dir: Path):
    out_dir.mkdir(parents=True, exist_ok=True)
    save_states_csv(out_dir / "emg_processed.csv", results["emg"])
    for sid, states in results["imu"].items():
        save_states_csv(out_dir / f"imu_sensor_{sid}_processed.csv", states)
    save_states_csv(out_dir / "camera_processed.csv", results["camera"])
    fusion_input = save_event_streams(results, out_dir)
    summary = {
        "subject": results["trial"].parent.name,
        "trial": results["trial"].name,
        "emg_samples": len(results["emg"]),
        "imu_samples_by_sensor_id": {str(k): len(v) for k, v in results["imu"].items()},
        "camera_observations": len(results["camera"]),
        "camera_valid_arm": sum(s.arm.valid for s in results["camera"]),
        "camera_valid_hand": sum(s.hand.tracking_valid for s in results["camera"]),
        "vision_config": asdict(results.get("vision_config", VisionConfig())),
        "camera_shoulder_reference_m": results["camera"][0].arm.shoulder_reference
        if results["camera"]
        else None,
        "camera_shoulder_rejected": sum(s.arm.shoulder_rejected for s in results["camera"]),
        "camera_shoulder_substituted": sum(s.arm.shoulder_substituted for s in results["camera"]),
        "camera_shoulder_bounded": sum(s.arm.shoulder_bounded for s in results["camera"]),
        "camera_elbow_angles_from_substituted_shoulder": sum(
            s.arm.elbow_angle_source == "substituted_shoulder" for s in results["camera"]
        ),
        "trial_start_ns": results.get("trial_start_ns"),
        "timing": results.get("timing", {}),
        "time_column": results.get("time_column"),
        "fusion_input": fusion_input,
        "common_window_s_before_internal_gaps": results.get("common_window_s"),
        "calibration_note": "First 0.5s preview baseline/gyro bias, not verified stationary/resting",
        "synchronization_note": "Common host time origin; physical sensor alignment and timing accuracy not validated",
        "imu_mapping_note": "Sensor 0=forearm, sensor 1=upper arm; orientation frame alignment still uncalibrated",
    }
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    if plt is not None:
        plot_emg_imu(results, show=False, save_to=out_dir / "emg_imu_preview.png")
        plot_camera(results, show=False, save_to=out_dir / "camera_preview.png")
        plot_imu_orientation(results, show=False, save_to=out_dir / "imu_orientation_preview.png")


def _sec(times: list[int], origin: int) -> list[float]:
    return [relative_seconds(t, origin) for t in times]


def plot_emg_imu(results: dict, show: bool = True, save_to: Path | None = None):
    if plt is None:
        print("Install matplotlib to plot: pip install matplotlib")
        return
    raw = results["emg_raw"]
    imu_raw = results["imu_raw"]
    ids = sorted(imu_raw)
    if not raw and not ids:
        return
    trial_start = results["trial_start_ns"]
    origin = trial_start
    window_s = None
    title = None
    xlabel = "Time from trial start [s]"
    if results.get("emg_imu_time_axis", "overlap") == "overlap":
        if {0, 1}.issubset(ids):
            window_ns = common_sample_window_ns(
                results["emg"], *(results["imu"][sid] for sid in ids)
            )
        else:
            window_ns = None
        if window_ns is not None:
            origin, end = window_ns
            window_s = (0.0, relative_seconds(end, origin))
            xlabel = "Time from common EMG/IMU start [s]"
            first = relative_seconds(origin, trial_start)
            last = relative_seconds(end, trial_start)
            title = f"Common timestamp interval · trial time {first:+.3f} to {last:+.3f} s"
        else:
            title = "No common EMG and both-IMU interval · showing trial time"

    def plot_series(ax, times, values, **kwargs):
        plot_samples(ax, times, values, window_s=window_s, **kwargs)

    nrows = 2 + 4 * len(ids)
    fig, axes = plt.subplots(
        nrows, 1, figsize=(14, max(6, 2.0 * nrows)), sharex=True, squeeze=False
    )
    axes = [a[0] for a in axes]
    if raw:
        t = _sec([sample_time_ns(r) for r in raw], origin)
        gap = EMGConfig().max_sample_gap
        plot_series(axes[0], t, [float(r["value"]) for r in raw], max_gap_s=gap, linewidth=0.6)
        axes[0].set_title("EMG raw ADC")
        states = results["emg"]
        plot_series(
            axes[1],
            _sec([s.timestamp_ns for s in states], origin),
            [s.activity if s.activity is not None else math.nan for s in states],
            max_gap_s=gap,
        )
        axes[1].set_title("EMG processed activity (provisional baseline)")
    axisnames = "xyz"
    for i, sid in enumerate(ids):
        rows = imu_raw[sid]
        states = results["imu"][sid]
        t = _sec([sample_time_ns(r) for r in rows], origin)
        tf = _sec([s.timestamp_ns for s in states], origin)
        base = 2 + i * 4
        for j, axis in enumerate(axisnames):
            plot_series(
                axes[base],
                t,
                [float(r[f"accel_{axis}"]) for r in rows],
                label=axis,
                max_gap_s=IMUConfig().max_sample_gap,
            )
            plot_series(
                axes[base + 1],
                tf,
                [s.accel[j] if s.accel is not None else math.nan for s in states],
                label=axis,
                max_gap_s=IMUConfig().max_sample_gap,
            )
            plot_series(
                axes[base + 2],
                t,
                [float(r[f"gyro_{axis}"]) for r in rows],
                label=axis,
                max_gap_s=IMUConfig().max_sample_gap,
            )
            plot_series(
                axes[base + 3],
                tf,
                [s.gyro[j] if s.gyro is not None else math.nan for s in states],
                label=axis,
                max_gap_s=IMUConfig().max_sample_gap,
            )
            label = IMU_SENSOR_LABELS.get(sid, f"IMU sensor={sid}")
            for j, suffix in enumerate(
                (
                    "Accel raw [g]",
                    "Accel filtered [g]",
                    "Gyro raw [deg/s]",
                    "Gyro filtered [deg/s]",
                )
            ):
                axes[base + j].set_title(f"{label} — {suffix}")
                axes[base + j].legend(loc="upper right", ncol=3)
    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.axvline(0, color="grey", linestyle=":", linewidth=0.8)
    if window_s is not None:
        axes[-1].set_xlim(*window_s)
    if title is not None:
        fig.suptitle(title)
    axes[-1].set_xlabel(xlabel)
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=140)
    if show:
        plt.show()
    else:
        plt.close(fig)


def match_ylim(ax_raw, ax_filtered):
    raw_min, raw_max = ax_raw.get_ylim()
    filtered_min, filtered_max = ax_filtered.get_ylim()

    y_min = min(raw_min, filtered_min)
    y_max = max(raw_max, filtered_max)

    ax_raw.set_ylim(y_min, y_max)
    ax_filtered.set_ylim(y_min, y_max)


def plot_camera(results: dict, show: bool = True, save_to: Path | None = None):
    if plt is None:
        print("Install matplotlib to plot: pip install matplotlib")
        return

    source = results["camera_raw"]
    states = results["camera"]

    if not source or not states:
        print("No camera data to preview")
        return

    # Match raw pose and observations to processed timestamps
    poses_by_time, _ = index_camera_frames(source.get("data", []))
    observations_by_time, _ = index_camera_frames(source.get("observations", []))

    poses = [poses_by_time.get(state.timestamp_ns, {}) for state in states]

    observations = [observations_by_time.get(state.timestamp_ns, {}) for state in states]

    side = source.get("side") or "left"
    origin = results["trial_start_ns"]
    t = _sec([s.timestamp_ns for s in states], origin)

    fig, axes = plt.subplots(
        10,
        1,
        figsize=(14, 21),
        sharex=True,
    )

    # ========================================================
    # ARM POSITION - RAW VS FILTERED
    # ========================================================

    gap = results.get("vision_config", VisionConfig()).max_tracking_gap_s
    for k, joint in enumerate(("shoulder", "elbow", "wrist")):
        vals_raw = [(p.get("keypoints_camera_m") or {}).get(f"{side}_{joint}") for p in poses]

        vals_filtered = [getattr(state.arm, joint) for state in states]

        reference = next((point for point in vals_raw if point is not None), None)

        if reference is None:
            continue

        for a, axis_name in enumerate(("X", "Y", "Z")):
            raw_values = [
                (point[a] - reference[a]) * 100 if point is not None else math.nan
                for point in vals_raw
            ]

            filtered_values = [
                (point[a] - reference[a]) * 100 if point is not None else math.nan
                for point in vals_filtered
            ]

            plot_samples(axes[2 * k], t, raw_values, max_gap_s=gap, label=axis_name)
            plot_samples(axes[2 * k + 1], t, filtered_values, max_gap_s=gap, label=axis_name)

        axes[2 * k].set_title(f"{joint.title()} XYZ - Raw (relative)")

        axes[2 * k + 1].set_title(f"{joint.title()} XYZ - Filtered (relative)")

        axes[2 * k].set_ylabel("cm")
        axes[2 * k + 1].set_ylabel("cm")

        axes[2 * k].legend()
        axes[2 * k + 1].legend()

        match_ylim(axes[2 * k], axes[2 * k + 1])

    # ========================================================
    # FINGER CURL - RAW VS FILTERED
    # ========================================================

    fingers = ("index", "middle", "ring", "pinky")

    for finger in fingers:
        raw_values = [
            (
                obs.get("finger_curl_deg", {}).get(finger, math.nan)
                if obs.get("hand_visible", False)
                else math.nan
            )
            for obs in observations
        ]

        filtered_values = [
            state.hand.finger_curl.get(finger, math.nan) if state.hand.tracking_valid else math.nan
            for state in states
        ]

        # Same finger color in both plots
        (line,) = plot_samples(axes[6], t, raw_values, max_gap_s=gap, label=finger)
        plot_samples(
            axes[7], t, filtered_values, max_gap_s=gap, label=finger, color=line.get_color()
        )
        velocity = [state.hand.finger_curl_velocity.get(finger, math.nan) for state in states]
        plot_samples(axes[8], t, velocity, max_gap_s=gap, label=finger, color=line.get_color())

    axes[6].set_title("Finger Curl - Raw")
    axes[7].set_title("Finger Curl - Filtered (EMA)")
    axes[8].set_title("Finger Curl Velocity (+ closing, - opening)")
    axes[8].set_ylabel("deg/s")
    axes[8].axhline(0, color="grey", linestyle=":", linewidth=0.8)

    for ax in axes[6:8]:
        ax.set_ylabel("deg")
    for ax in axes[6:9]:
        ax.legend(loc="upper right", ncol=4)

    match_ylim(axes[6], axes[7])

    # ========================================================
    # CAMERA VALIDITY FLAGS
    # ========================================================

    axes[9].step(
        t,
        [int(s.hand.tracking_valid) for s in states],
        where="post",
        label="hand tracked",
    )

    axes[9].step(
        t,
        [int(s.arm.valid) for s in states],
        where="post",
        label="arm valid",
    )

    axes[9].set_title("Camera Validity Flags")
    axes[9].set_ylim(-0.1, 1.1)
    axes[9].legend(loc="upper right")

    # ========================================================
    # PLOT SETTINGS
    # ========================================================

    for ax in axes:
        ax.grid(True, alpha=0.3)

    axes[-1].set_xlabel("Time from trial start [s]")

    fig.tight_layout()

    if save_to:
        fig.savefig(save_to, dpi=140)

    if show:
        plt.show()
    else:
        plt.close(fig)


def quat_to_euler(q: tuple[float, float, float, float]):
    """Quaternion (w,x,y,z) to roll/pitch/yaw in degrees, for preview only."""
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def plot_imu_orientation(results: dict, show: bool = True, save_to: Path | None = None):
    """Preview RPY for each IMU; the saved estimate remains a quaternion."""
    if plt is None:
        print("Install matplotlib to plot: pip install matplotlib")
        return
    imu_states = results["imu"]
    if not imu_states:
        print("No IMU data to preview")
        return

    ids = sorted(imu_states)
    fig, axes = plt.subplots(len(ids), 1, figsize=(14, 4 * len(ids)), sharex=True, squeeze=False)
    for ax, sid in zip((row[0] for row in axes), ids, strict=False):
        states = imu_states[sid]
        t = _sec([s.timestamp_ns for s in states], results["trial_start_ns"])
        angles = [
            quat_to_euler(s.orientation_quat)
            if s.orientation_valid and s.orientation_quat is not None
            else (math.nan, math.nan, math.nan)
            for s in states
        ]
        for index, name in enumerate(("Roll (X)", "Pitch (Y)", "Yaw (Z)")):
            plot_samples(
                ax,
                t,
                [row[index] for row in angles],
                max_gap_s=IMUConfig().max_sample_gap,
                label=name,
            )
        ax.set_title(f"{IMU_SENSOR_LABELS.get(sid, f'IMU sensor={sid}')} - Orientation")
        ax.set_ylabel("Angle [deg]")
        ax.legend(loc="upper right", ncol=3)
        ax.grid(True, alpha=0.3)
        print(
            f"IMU{sid} orientation valid: {sum(s.orientation_valid for s in states)}/{len(states)}"
        )
    axes[-1][0].set_xlabel("Time from trial start [s]")
    fig.suptitle("IMU Orientation Estimation")
    fig.tight_layout()
    if save_to:
        fig.savefig(save_to, dpi=140)
    if show:
        plt.show()
    else:
        plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trial", type=Path, help="Trial folder or trial.json")
    parser.add_argument("--recordings", type=Path, default=RECORDINGS_DIR)
    parser.add_argument(
        "--output", type=Path, help="New folder for a selected trial, or a root for the menu"
    )
    parser.add_argument(
        "--emg-imu-time-axis",
        choices=("overlap", "trial"),
        default="overlap",
        help="Use the shared recorded interval or full trial time for the EMG/IMU figure",
    )
    parser.add_argument(
        "--shoulder-mode",
        choices=("original", "limited", "fixed"),
        default=VisionConfig().shoulder_mode,
    )
    parser.add_argument(
        "--shoulder-window",
        type=float,
        default=VisionConfig().shoulder_reference_window_s,
        help="Initial stationary calibration window in seconds",
    )
    parser.add_argument(
        "--shoulder-limit",
        type=float,
        default=VisionConfig().shoulder_max_displacement_m,
        help="Maximum displacement from the reference in metres",
    )
    parser.add_argument(
        "--shoulder-boundary-tolerance",
        type=float,
        default=VisionConfig().shoulder_boundary_tolerance_m,
        help="Input tolerance near the boundary in metres (0 for strict rejection)",
    )
    args = parser.parse_args()
    config = VisionConfig(
        shoulder_mode=args.shoulder_mode,
        shoulder_reference_window_s=args.shoulder_window,
        shoulder_max_displacement_m=args.shoulder_limit,
        shoulder_boundary_tolerance_m=args.shoulder_boundary_tolerance,
    )
    if args.trial is not None:
        if args.output is None:
            parser.error("--trial requires --output")
        trial = args.trial.parent if args.trial.is_file() else args.trial
        if not trial.is_dir():
            parser.error("Choose an existing trial")
        if args.output.resolve().is_relative_to(trial.resolve()):
            parser.error("Choose an output folder outside the source trial")
        try:
            results = process_trial(
                trial,
                vision_config=config,
                emg_imu_time_axis=args.emg_imu_time_axis,
            )
            args.output.mkdir(parents=True, exist_ok=False)
            save_results(results, args.output)
        except (OSError, ValueError, KeyError, TypeError) as error:
            parser.exit(1, f"Could not process trial: {error}\n")
        print(f"Saved processed signals: {args.output}")
        return 0
    output_root = args.output or PROCESSED_DIR
    while True:
        print("\n======================================")
        print(" AURORA PREPROCESSING - OFFLINE TEST")
        print("======================================")
        print("1. Preview EMG + both IMUs")
        print("2. Preview camera + finger tracking")
        print("3. Preview IMU Orientation")
        print("4. Process one recording + save CSV/JSONL/graphs")
        print("5. Process all recordings")
        print("6. Exit")
        choice = input("Select mode: ").strip()
        if choice == "6":
            return 0
        if choice in ("1", "2", "3", "4"):
            trial = _select_trial(args.recordings)
            if trial is None:
                continue
            try:
                results = process_trial(
                    trial,
                    save=(choice == "4"),
                    vision_config=config,
                    output_dir=output_root / trial.relative_to(args.recordings),
                    emg_imu_time_axis=args.emg_imu_time_axis,
                )
                if choice == "1":
                    plot_emg_imu(results)
                elif choice == "2":
                    plot_camera(results)
                elif choice == "3":
                    plot_imu_orientation(results)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                print(f"Cannot process trial: {exc}")
        elif choice == "5":
            trials = find_trials(args.recordings)
            print(f"Found {len(trials)} trials")
            for trial in trials:
                try:
                    process_trial(
                        trial,
                        save=True,
                        vision_config=config,
                        output_dir=output_root / trial.relative_to(args.recordings),
                        emg_imu_time_axis=args.emg_imu_time_axis,
                    )
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    print(f"Skipped {trial}: {exc}")
        else:
            print("Invalid selection")


if __name__ == "__main__":
    raise SystemExit(main())
