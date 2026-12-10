# Jonas Gerne
"""AURORA IMU V1 validation (read-only inputs).

Run from Preprocessing/:
  python validate_imu.py --subject S100
  python validate_imu.py --subject S100 --plot

Expected project layout:
  outputs/recordings/S100/T013_.../ble/imu.csv
  outputs/processed/S100/T013_.../imu_sensor_0_processed.csv
  outputs/processed/S100/T013_.../imu_sensor_1_processed.csv

Outputs:
  outputs/validation/imu/imu_diagnostics.csv
  outputs/validation/imu/imu_by_group.csv
  outputs/validation/imu/*.png (with --plot)

IMU0 = forearm, IMU1 = upper arm (project mapping). Does not verify
sensor-to-body alignment. 90 degrees is only an approximate manual target.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
GROUPS = {
    "table_stationary": range(1, 4),
    "mounted_stationary": range(4, 7),
    "four_step_movement": range(10, 13),
    "forearm_90deg": range(13, 16),
    "sideways_90deg": range(16, 19),
    "arm_forward_down": range(29, 32),
}
GROUP_BY_N = {n: g for g, ns in GROUPS.items() for n in ns}
STATIONARY = {"table_stationary", "mounted_stationary"}


def load_csv(path: Path):
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def scalar(rows, col):
    values = []
    for r in rows:
        try:
            values.append(float(r[col]))
        except (ValueError, KeyError, TypeError):
            values.append(float("nan"))
    return np.asarray(values, dtype=float)


def timestamps(rows, key):
    values = []
    for r in rows:
        try:
            values.append(int(r[key]))
        except (ValueError, KeyError, TypeError):
            values.append(-1)
    return np.asarray(values, dtype=np.int64)


def json_vectors(rows, col, width):
    result = np.full((len(rows), width), np.nan)
    for i, r in enumerate(rows):
        try:
            val = json.loads(r.get(col, "") or "null")
            if isinstance(val, list) and len(val) == width:
                result[i] = [float(x) for x in val]
        except (TypeError, ValueError, OverflowError):
            pass
    return result


def bool_array(rows, col):
    return np.asarray(
        [str(r.get(col, "")).lower() in ("true", "1", "yes") for r in rows], dtype=bool
    )


def stat(x, method="median"):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if not len(x):
        return float("nan")
    if method == "median":
        return float(np.median(x))
    if method == "std":
        return float(np.std(x))
    if method == "p95":
        return float(np.percentile(x, 95))
    if method == "max":
        return float(np.max(x))
    raise ValueError(method)


def angle_deg(q, reference):
    """Quaternion geodesic distance; invariant to q -> -q, degrees [0,180]."""
    q = np.asarray(q, dtype=float)
    ref = np.asarray(reference, dtype=float)
    qnorm = np.linalg.norm(q, axis=-1)
    rnorm = np.linalg.norm(ref)
    dot = np.sum(q * ref, axis=-1) / np.maximum(qnorm * rnorm, 1e-12)
    return np.degrees(2 * np.arccos(np.clip(np.abs(dot), 0.0, 1.0)))


def representative_quat(q):
    """Representative unit quaternion, correcting sign before averaging."""
    if len(q) == 0:
        return None
    qq = q.copy()
    base = qq[0] / np.linalg.norm(qq[0])
    qq *= np.where(qq @ base < 0, -1.0, 1.0)[:, None]
    mean = np.mean(qq / np.linalg.norm(qq, axis=1)[:, None], axis=0)
    norm = np.linalg.norm(mean)
    return mean / norm if norm > 1e-9 else base


def time_stats(t):
    t = t[t > 0]
    if len(t) < 2:
        return {"sampling_hz": float("nan"), "non_increasing_ts": 0, "max_gap_ms": float("nan")}
    dt = np.diff(t).astype(float) * 1e-9
    pos = dt[dt > 0]
    return {
        "sampling_hz": 1 / stat(pos) if len(pos) else float("nan"),
        "non_increasing_ts": int(np.count_nonzero(dt <= 0)),
        "max_gap_ms": stat(pos, "max") * 1e3,
    }


def analyze(trial, sid):
    processed = (
        ROOT
        / "outputs"
        / "processed"
        / trial.parent.name
        / trial.name
        / f"imu_sensor_{sid}_processed.csv"
    )
    proc = load_csv(processed)
    raw_rows = load_csv(trial / "ble" / "imu.csv")
    raw = [r for r in raw_rows if str(r.get("sensor", "")).strip() == str(sid)]
    n = int(re.match(r"T(\d+)", trial.name, re.I).group(1))
    group = GROUP_BY_N[n]
    row = {
        "subject": trial.parent.name,
        "trial": trial.name,
        "test_number": n,
        "test_group": group,
        "sensor": sid,
        "sensor_label": "forearm" if sid == 0 else "upper_arm",
        "processed_n": len(proc),
        "raw_n": len(raw),
        "notes": "",
    }
    if not proc:
        row["notes"] = "processed IMU file missing/empty"
        return row, None
    ts = timestamps(proc, "timestamp_ns")
    good_t = ts > 0
    origin = ts[good_t][0] if np.any(good_t) else 0
    t = (ts.astype(float) - float(origin)) * 1e-9
    valid = bool_array(proc, "valid")
    orientation_valid = bool_array(proc, "orientation_valid")
    accel = json_vectors(proc, "accel", 3)
    gyro = json_vectors(proc, "gyro", 3)
    quat = json_vectors(proc, "orientation_quat", 4)
    good_a = valid & np.all(np.isfinite(accel), axis=1)
    good_g = valid & np.all(np.isfinite(gyro), axis=1)
    norm = np.linalg.norm(quat, axis=1)
    good_q = orientation_valid & np.all(np.isfinite(quat), axis=1) & (norm > 0.1) & good_t
    row.update(time_stats(ts))
    row["valid_pct"] = 100 * np.mean(valid)
    row["orientation_valid_pct"] = 100 * np.mean(good_q)
    row["accel_norm_median_g"] = stat(np.linalg.norm(accel[good_a], axis=1))
    row["accel_norm_sd_g"] = stat(np.linalg.norm(accel[good_a], axis=1), "std")
    row["gyro_norm_median_dps"] = stat(np.linalg.norm(gyro[good_g], axis=1))
    row["gyro_norm_p95_dps"] = stat(np.linalg.norm(gyro[good_g], axis=1), "p95")
    row["gyro_axis_sd_mean_dps"] = (
        stat(np.std(gyro[good_g], axis=0)) if np.any(good_g) else float("nan")
    )
    row["quat_norm_max_error"] = stat(np.abs(norm[good_q] - 1.0), "max")
    row["orientation_peak_relative_deg"] = float("nan")
    row["orientation_start_end_deg"] = float("nan")
    row["orientation_first_last_0p5s_deg"] = float("nan")
    row["orientation_range_first_1s_deg"] = float("nan")
    row["orientation_range_last_1s_deg"] = float("nan")
    row["orientation_max_from_initial_deg"] = float("nan")
    q_t = t[good_q]
    q = quat[good_q]
    if len(q) >= 2:
        first = (q_t >= 0) & (q_t < 0.5)
        last = q_t > q_t[-1] - 0.5
        initial = (
            representative_quat(q[first])
            if np.count_nonzero(first) >= 2
            else q[0] / np.linalg.norm(q[0])
        )
        terminal = (
            representative_quat(q[last])
            if np.count_nonzero(last) >= 2
            else q[-1] / np.linalg.norm(q[-1])
        )
        a = angle_deg(q, initial)
        row["orientation_peak_relative_deg"] = stat(a, "max")
        row["orientation_max_from_initial_deg"] = row["orientation_peak_relative_deg"]
        row["orientation_start_end_deg"] = float(angle_deg(q[-1], q[0]))
        row["orientation_first_last_0p5s_deg"] = float(angle_deg(terminal, initial))
        row["orientation_range_first_1s_deg"] = stat(a[q_t < 1.0], "max")
        row["orientation_range_last_1s_deg"] = stat(a[q_t > q_t[-1] - 1.0], "max")
    # Compare raw and processed gyro at nearest timestamp (descriptive noise reduction).
    # Values are gyro dps; timestamps are host-monotonic aligned, not clock-reconstructed here.
    raw_t = timestamps(raw, "synced_host_monotonic_ns")
    raw_gyro = (
        np.column_stack([scalar(raw, f"gyro_{ax}") for ax in "xyz"]) if raw else np.empty((0, 3))
    )
    raw_acc = (
        np.column_stack([scalar(raw, f"accel_{ax}") for ax in "xyz"]) if raw else np.empty((0, 3))
    )
    row["raw_gyro_axis_sd_mean_dps"] = (
        stat(np.std(raw_gyro[np.all(np.isfinite(raw_gyro), axis=1)], axis=0))
        if len(raw_gyro) and np.any(np.all(np.isfinite(raw_gyro), axis=1))
        else float("nan")
    )
    row["raw_accel_norm_sd_g"] = (
        stat(np.linalg.norm(raw_acc[np.all(np.isfinite(raw_acc), axis=1)], axis=1), "std")
        if len(raw_acc)
        else float("nan")
    )
    row["raw_vs_filtered_gyro_sd_ratio"] = (
        row["gyro_axis_sd_mean_dps"] / row["raw_gyro_axis_sd_mean_dps"]
        if math.isfinite(row["raw_gyro_axis_sd_mean_dps"])
        and row["raw_gyro_axis_sd_mean_dps"] > 1e-9
        else float("nan")
    )
    row["raw_vs_filtered_accel_sd_ratio"] = (
        row["accel_norm_sd_g"] / row["raw_accel_norm_sd_g"]
        if math.isfinite(row["raw_accel_norm_sd_g"]) and row["raw_accel_norm_sd_g"] > 1e-9
        else float("nan")
    )
    # Dynamic magnitude changes can make these global SD ratios misleading;
    # do not interpret as noise suppression without inspecting stationary windows.
    notes = []
    if row["non_increasing_ts"]:
        notes.append("non-increasing processed timestamps")
    if row["orientation_valid_pct"] < 90:
        notes.append("orientation valid <90%")
    if not raw:
        notes.append("raw BLE IMU absent; raw/filter comparison unavailable")
    if group not in STATIONARY:
        notes.append("90-degree target and physical recovery not independently verified")
    row["notes"] = "; ".join(notes)
    plot_data = {
        "t": t,
        "gyro": gyro,
        "accel": accel,
        "q_t": q_t,
        "rel_angles": angle_deg(q, initial) if len(q) >= 2 else np.full(len(q), np.nan),
        "raw_t": (raw_t.astype(float) - float(origin)) * 1e-9 if len(raw_t) else np.asarray([]),
        "raw_gyro": raw_gyro,
    }
    return row, plot_data


def save_csv(path, rows):
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def save_plot(trial, sensor_data, dest):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axs = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    for sid, data in sensor_data.items():
        t = data["t"]
        gy = data["gyro"]
        gt = np.linalg.norm(gy, axis=1)
        axs[0].plot(t, gt, label=f"IMU{sid} filtered |gyro|", linewidth=1)
        if data["raw_t"].size:
            rg = np.linalg.norm(data["raw_gyro"], axis=1)
            axs[0].plot(data["raw_t"], rg, alpha=0.25, linewidth=0.6, label=f"IMU{sid} raw |gyro|")
        axs[1].plot(
            t, np.linalg.norm(data["accel"], axis=1), label=f"IMU{sid} |accel|", linewidth=1
        )
        axs[2].plot(
            data["q_t"], data["rel_angles"], label=f"IMU{sid} relative rotation", linewidth=1.3
        )
    for ax in axs:
        ax.legend(loc="upper right", fontsize=9)
        ax.grid(alpha=0.3)
    axs[0].set_ylabel("Gyroscope [deg/s]")
    axs[1].set_ylabel("Acceleration [g]")
    axs[2].set_ylabel("From initial quaternion [deg]")
    axs[2].set_xlabel("Time from first processed IMU sample [s]")
    fig.suptitle(f"{trial.parent.name} / {trial.name} — IMU diagnostics")
    fig.tight_layout()
    dest.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(dest, dpi=135)
    plt.close(fig)


def group_report(records):
    grouped = defaultdict(list)
    for r in records:
        grouped[(r["subject"], r["test_group"], r["sensor"])].append(r)
    fields = [
        "orientation_peak_relative_deg",
        "orientation_first_last_0p5s_deg",
        "gyro_norm_median_dps",
        "accel_norm_median_g",
        "accel_norm_sd_g",
        "raw_vs_filtered_gyro_sd_ratio",
        "raw_vs_filtered_accel_sd_ratio",
        "orientation_valid_pct",
    ]
    result = []
    for (sub, group, sid), items in sorted(grouped.items()):
        r = {"subject": sub, "test_group": group, "sensor": sid, "n_trials": len(items)}
        for field in fields:
            vals = [float(x.get(field, float("nan"))) for x in items]
            r[f"{field}_median"] = stat(vals)
            r[f"{field}_min"] = (
                float(np.nanmin(vals)) if np.any(np.isfinite(vals)) else float("nan")
            )
            r[f"{field}_max"] = (
                float(np.nanmax(vals)) if np.any(np.isfinite(vals)) else float("nan")
            )
        result.append(r)
    return result


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--subject", default=None, help="e.g. S100 (omit for all)")
    ap.add_argument("--plot", action="store_true", help="save diagnostic PNGs per trial")
    ap.add_argument("--recordings", type=Path, default=ROOT / "outputs" / "recordings")
    ap.add_argument("--output", type=Path, default=ROOT / "outputs" / "validation" / "imu")
    args = ap.parse_args()
    root = args.recordings
    if not root.is_dir():
        ap.error(f"Recordings directory not found: {root}")
    subjects = (
        [root / args.subject] if args.subject else sorted(x for x in root.iterdir() if x.is_dir())
    )
    all_rows = []
    for subject in subjects:
        if not subject.is_dir():
            print(f"No recordings found for {subject.name}")
            continue
        for trial in sorted(subject.iterdir()):
            m = re.match(r"T(\d+)(?:_|$)", trial.name, re.I)
            if not trial.is_dir() or not m or int(m.group(1)) not in GROUP_BY_N:
                continue
            plot_data = {}
            for sid in (0, 1):
                row, data = analyze(trial, sid)
                all_rows.append(row)
                if data is not None:
                    plot_data[sid] = data
                print(
                    f"{subject.name} T{row['test_number']:03d} IMU{sid} {row['test_group']:<22} "
                    f"valid={row.get('orientation_valid_pct', float('nan')):.1f}% "
                    f"peak={row.get('orientation_peak_relative_deg', float('nan')):.1f}° "
                    f"first-last={row.get('orientation_first_last_0p5s_deg', float('nan')):.1f}°"
                )
            if args.plot and plot_data:
                save_plot(trial, plot_data, args.output / f"{subject.name}_{trial.name}_imu.png")
    if not all_rows:
        print("No recognized trials found. Expected T001_... etc. under outputs/recordings/S100/.")
        return 1
    out = args.output
    save_csv(out / "imu_diagnostics.csv", all_rows)
    save_csv(out / "imu_by_group.csv", group_report(all_rows))
    print(f"\nAnalyzed {len(all_rows) // 2} trials, {len(all_rows)} IMU rows.")
    print(f"Saved: {out / 'imu_diagnostics.csv'}")
    print(f"Saved: {out / 'imu_by_group.csv'}")
    if args.plot:
        print(f"Saved plots to: {out}")
    print("NOTE: peak is relative to initial orientation, not measured 90° accuracy.")
    print(
        "NOTE: first-last is a net difference, not recovery proof unless the arm returned to start."
    )
    print("NOTE: raw/filtered SD ratio includes true movement; interpret alongside plots.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
