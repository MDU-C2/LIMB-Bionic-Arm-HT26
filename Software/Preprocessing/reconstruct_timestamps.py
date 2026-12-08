"""Shared recording time reference for AURORA offline preprocessing.

This module DOES NOT rewrite EMG, IMU, or camera timestamps.
Relative time is a presentation coordinate, not proof of exact sensor sync.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from statistics import median


START_KEY = "trial_started_host_monotonic_ns"


def relative_seconds(timestamp_ns: int, trial_start_ns: int) -> float:
    """Convert an existing host-monotonic timestamp to trial-relative seconds."""
    return (int(timestamp_ns) - int(trial_start_ns)) / 1e9


def get_trial_start(trial: Path) -> int:
    """Read common trial start from metadata, falling back to first available data.

    Metadata from BLE/camera should agree. A disagreement is treated as an
    error rather than hiding a potentially broken recording reference.
    The fallback is only a plot origin, NOT verified BLE/camera synchronization.
    """
    trial = Path(trial)
    starts = []
    for path in (trial / "trial.json", trial / "ble" / "meta.json",
                 trial / "camera" / "meta.json", trial / "meta.json"):
        if not path.is_file():
            continue
        meta = json.loads(path.read_text(encoding="utf-8-sig"))
        start = meta.get(START_KEY)
        if start is not None:
            starts.append((path, int(start)))

    if starts:
        different = {value for _, value in starts}
        if len(different) != 1:
            raise ValueError("Conflicting trial start timestamps in metadata: " + str(starts))
        return starts[0][1]

    # Backward compatibility with recordings that predate common-start metadata.
    first_times = []
    for file_name in ("emg.csv", "imu.csv"):
        path = trial / "ble" / file_name
        if not path.is_file():
            continue
        with path.open(newline="", encoding="utf-8-sig") as stream:
            for row in csv.DictReader(stream):
                value = row.get("synced_host_monotonic_ns")
                if value:
                    first_times.append(int(value))
                    break

    pose_path = trial / "camera" / "pose.json"
    if pose_path.is_file():
        pose = json.loads(pose_path.read_text(encoding="utf-8-sig"))
        if isinstance(pose, dict):
            for key in ("data", "observations"):
                for frame in pose.get(key, []):
                    value = frame.get("host_monotonic_ns")
                    if value is not None:
                        first_times.append(int(value))
                        break

    if not first_times:
        raise ValueError(f"No common trial start or timestamps found in {trial}")

    print("WARNING: missing common trial start metadata; using earliest available timestamp as plot origin")
    return min(first_times)


def fusion_duration_ns(trial: Path, origin_ns: int, last_sample_ns: int) -> tuple[int, str]:
    """Prefer the protocol window, then the recorded stop, then observed coverage."""
    metadata = []
    for path in (trial / "trial.json", trial / "meta.json",
                 trial / "ble" / "meta.json", trial / "camera" / "meta.json"):
        if path.is_file():
            metadata.append(json.loads(path.read_text(encoding="utf-8-sig")))
    for meta in metadata:
        protocol = meta.get("protocol")
        scheduled = protocol.get("recording_seconds") if isinstance(protocol, dict) else None
        if type(scheduled) in (float, int) and math.isfinite(scheduled) and scheduled > 0:
            return round(scheduled * 1e9), "protocol.recording_seconds"
    stops = [meta.get("recording_ended_host_monotonic_ns") for meta in metadata]
    stops = [stop for stop in stops if type(stop) is int and stop >= origin_ns]
    if stops:
        return max(stops) - origin_ns, "recording_ended_host_monotonic_ns"
    return max(0, last_sample_ns - origin_ns), "last_recorded_sample"


def align_complete_emg(rows, origin_ns, duration_ns):
    """Anchor a complete EMG capture to the trial window, preserving sample spacing."""
    if len(rows) < 2 or duration_ns <= 0 or any(not row.get("host_monotonic_ns") for row in rows):
        return None
    if len({row.get("connection_generation") for row in rows}) > 1:
        return None
    stamps = [int(row["synced_host_monotonic_ns"]) for row in rows]
    receipts = [int(row["host_monotonic_ns"]) for row in rows]
    start, end = min(stamps), max(stamps)
    window_end = origin_ns + duration_ns
    # Allow packet timing at the edges without stretching a partial capture.
    edge_tolerance_ns = min(100_000_000, duration_ns // 20)
    if (
        abs(min(receipts) - origin_ns) > edge_tolerance_ns
        or abs(max(receipts) - window_end) > edge_tolerance_ns
        or abs((end - start) - duration_ns) > 2 * edge_tolerance_ns
        or end == start
    ):
        return None
    for row, stamp in zip(rows, stamps):
        row["input_timestamp_ns"] = stamp
        row["synced_host_monotonic_ns"] = origin_ns + round((stamp - start) * duration_ns / (end - start))
    return {
        "method": "complete_capture_window",
        "input_start_ns": start,
        "input_end_ns": end,
        "output_start_ns": origin_ns,
        "output_end_ns": window_end,
        "scale": duration_ns / (end - start),
    }


def describe_timestamps(timestamps, origin, max_gap_s):
    """Report input-order errors and the coverage of the increasing subsequence."""
    accepted = []
    seen = set()
    duplicates = backward = 0
    for timestamp in timestamps:
        if timestamp in seen:
            duplicates += 1
        elif accepted and timestamp < accepted[-1]:
            backward += 1
        else:
            accepted.append(timestamp)
        seen.add(timestamp)
    gaps = [relative_seconds(b, a) for a, b in zip(accepted, accepted[1:])]
    return {
        "samples": len(timestamps),
        "first_s": relative_seconds(accepted[0], origin) if accepted else None,
        "last_s": relative_seconds(accepted[-1], origin) if accepted else None,
        "duplicates": duplicates,
        "out_of_order": backward,
        "gaps_above_limit": sum(gap > max_gap_s for gap in gaps),
        "largest_gap_s": max(gaps, default=None),
        "gap_limit_s": max_gap_s,
    }


def ble_timestamp_diagnostics(rows, origin, max_gap_s):
    stamps = [int(row["synced_host_monotonic_ns"]) for row in rows]
    diagnostics = describe_timestamps(stamps, origin, max_gap_s)
    receipt_deltas = []
    adjustments = []
    original_duplicates = 0
    original_seen = set()
    mapped_clock_reversals = 0
    previous_device = previous_stamp = previous_generation = None
    for row, stamp in zip(rows, stamps):
        if row.get("host_monotonic_ns"):
            receipt_deltas.append(relative_seconds(int(row["host_monotonic_ns"]), stamp))
        if row.get("original_synced_host_monotonic_ns"):
            original = int(row["original_synced_host_monotonic_ns"])
            adjustments.append(relative_seconds(stamp, original))
            original_duplicates += original in original_seen
            original_seen.add(original)
        device = int(row["device_time"]) if row.get("device_time") else None
        generation = row.get("connection_generation")
        # A reversal after a forward device tick points to the host mapping
        # or an offline CSV adjustment, rather than a repeated acquisition tick.
        if (device is not None and previous_device is not None and generation == previous_generation
                and device > previous_device and stamp <= previous_stamp):
            mapped_clock_reversals += 1
        previous_device, previous_stamp, previous_generation = device, stamp, generation
    diagnostics["median_receipt_minus_sample_s"] = median(receipt_deltas) if receipt_deltas else None
    diagnostics["nonincreasing_host_with_increasing_device"] = mapped_clock_reversals
    if adjustments:
        diagnostics["median_adjustment_from_original_s"] = median(adjustments)
        diagnostics["original_duplicates"] = original_duplicates
    return diagnostics


def common_sample_window_ns(*streams):
    """Return the common time range of valid, ordered sensor states."""
    bounds = []
    for states in streams:
        times = [state.timestamp_ns for state in states if state.valid]
        if not times:
            return None
        bounds.append((times[0], times[-1]))
    if not bounds:
        return None
    start = max(first for first, _ in bounds)
    end = min(last for _, last in bounds)
    return (start, end) if end > start else None


def plot_samples(ax, times, values, *, max_gap_s, window_s=None, **kwargs):
    """Plot increasing samples and break lines across large time gaps."""
    x, y = [], []
    last = -math.inf
    for time, value in zip(times, values, strict=True):
        if time <= last:
            continue
        if window_s is not None and not window_s[0] <= time <= window_s[1]:
            last = time
            continue
        if x and time - last > max_gap_s:
            x.append(time)
            y.append(math.nan)
        x.append(time)
        y.append(value)
        last = time
    return ax.plot(x, y, **kwargs)
