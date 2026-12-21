# Jonas Gerne, Majd
"""Run AURORA preprocessing validation on recordings and processed exports."""

from __future__ import annotations

import argparse
import contextlib
import csv
import json
import math
import re
import statistics as stats
import sys
from collections import defaultdict
from dataclasses import replace
from pathlib import Path
from statistics import median, pstdev

try:
    import numpy as np
except ImportError:
    np = None

from aurora.preprocessing.filters import EMGConfig, IMUConfig
from aurora.preprocessing.main import (
    IMU_SENSOR_LABELS,
    PREVIEW_CALIBRATION_S,
    PROCESSED_DIR,
    RECORDINGS_DIR,
    _first_window,
    _sec,
    load_csv,
    plt,
    process_camera,
    process_emg,
    process_imus,
)
from aurora.preprocessing.reconstruct_timestamps import get_trial_start, plot_samples
from aurora.preprocessing.vision import VisionConfig, VisionProcessor, index_camera_frames

VALIDATION_DIR = PROCESSED_DIR.parent / "validation"
DEFAULT_EMG_SAMPLING_RATE = EMGConfig().sampling_rate


# Overview of the exported sensor streams


OVERVIEW_GROUPS = {
    "table_stationary": set(range(1, 4)),
    "mounted_stationary": set(range(4, 7)),
    "hand_squeeze": set(range(7, 10)),
    "four_step_movement": set(range(10, 13)),
    "forearm_90deg": set(range(13, 16)),
    "sideways_90deg": set(range(16, 19)),
    "subpixel_off_stationary": set(range(19, 22)),
    "hand_open_close": set(range(23, 26)),
    "cup_open_grip": set(range(26, 29)),
    "arm_forward_down": set(range(29, 32)),
}
OVERVIEW_GROUP_BY_N = {n: label for label, numbers in OVERVIEW_GROUPS.items() for n in numbers}
OVERVIEW_STATIONARY = {"table_stationary", "mounted_stationary", "subpixel_off_stationary"}


def number_or_nan(value):
    try:
        x = float(value)
        return x if math.isfinite(x) else math.nan
    except (TypeError, ValueError):
        return math.nan


def boolean(value):
    return str(value).strip().lower() in ("true", "1", "yes")


def read_csv(path):
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def summary_median(values):
    clean = [v for v in values if math.isfinite(v)]
    return stats.median(clean) if clean else math.nan


def summary_sd(values):
    clean = [v for v in values if math.isfinite(v)]
    return stats.stdev(clean) if len(clean) >= 2 else math.nan


def summary_percentile(values, p):
    clean = sorted(v for v in values if math.isfinite(v))
    if not clean:
        return math.nan
    u = (len(clean) - 1) * p
    i = int(u)
    j = min(i + 1, len(clean) - 1)
    return clean[i] + (clean[j] - clean[i]) * (u - i)


def load_struct(raw):
    if isinstance(raw, (dict, list)):
        return raw
    if raw is None or str(raw).strip() == "":
        return None
    try:
        return json.loads(raw)
    except (TypeError, ValueError):
        return None


def vec3(value):
    obj = load_struct(value)
    if not isinstance(obj, (list, tuple)) or len(obj) != 3:
        return None
    xyz = [number_or_nan(v) for v in obj]
    return xyz if all(math.isfinite(v) for v in xyz) else None


def quaternion(value):
    obj = load_struct(value)
    if not isinstance(obj, (list, tuple)) or len(obj) != 4:
        return None
    q = [number_or_nan(v) for v in obj]
    norm = math.sqrt(sum(x * x for x in q))
    return q if all(math.isfinite(v) for v in q) and norm > 1e-8 else None


def summary_angle_deg(q1, q2):
    # Relative orientation magnitude, invariant to q -> -q.
    a = [v / math.sqrt(sum(x * x for x in q1)) for v in q1]
    b = [v / math.sqrt(sum(x * x for x in q2)) for v in q2]
    dot = abs(sum(x * y for x, y in zip(a, b, strict=False)))
    return math.degrees(2 * math.acos(min(1.0, max(0.0, dot))))


def timing(rows):
    ts = []
    for r in rows:
        value = r.get("timestamp_ns")
        with contextlib.suppress(ValueError, TypeError):
            ts.append(int(value))
    gaps = [(b - a) * 1e-9 for a, b in zip(ts, ts[1:], strict=False)]
    positive = [d for d in gaps if d > 0]
    dt = summary_median(positive)
    return {
        "n": len(rows),
        "duration_s": (ts[-1] - ts[0]) * 1e-9 if len(ts) > 1 else math.nan,
        "median_hz": 1 / dt if math.isfinite(dt) and dt > 0 else math.nan,
        "p95_dt_ms": summary_percentile(positive, 0.95) * 1000,
        "max_gap_ms": max(positive) * 1000 if positive else math.nan,
        "non_increasing_ts": sum(d <= 0 for d in gaps),
        # Diagnostic only: a >3x median interval is not proof of missing samples.
        "large_gaps": sum(d > 3 * dt for d in positive) if math.isfinite(dt) and dt > 0 else 0,
    }


def add_timing(out, name, rows):
    t = timing(rows)
    for key, value in t.items():
        out[f"{name}_{key}"] = value


def xyz_dist(a, b):
    return math.dist(a, b)


def camera_raw_geometry(path):
    if not path.is_file():
        return {}
    try:
        payload = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {"camera_raw_error": "unreadable_pose_json"}
    side = payload.get("side", "left")
    sh, el, wr = [], [], []
    for entry in payload.get("data", []):
        points = entry.get("keypoints_camera_m") or {}
        xyz = [vec3(points.get(f"{side}_{name}")) for name in ("shoulder", "elbow", "wrist")]
        if all(x is not None for x in xyz):
            sh.append(xyz[0])
            el.append(xyz[1])
            wr.append(xyz[2])
    out = {"camera_raw_complete_3d": len(sh), "camera_raw_side": side}
    if not sh:
        return out
    upper = [xyz_dist(a, b) * 100 for a, b in zip(sh, el, strict=False)]
    fore = [xyz_dist(a, b) * 100 for a, b in zip(el, wr, strict=False)]
    z = [v[2] for v in sh]
    shoulder_steps = [xyz_dist(a, b) * 100 for a, b in zip(sh, sh[1:], strict=False)]
    out.update(
        {
            "camera_shoulder_z_sd_cm": summary_sd(z) * 100,
            "camera_shoulder_z_unique": len(set(round(v, 3) for v in z)),
            "camera_shoulder_steps_over_5cm": sum(v > 5 for v in shoulder_steps),
            "camera_upper_length_median_cm": summary_median(upper),
            "camera_upper_length_sd_cm": summary_sd(upper),
            "camera_forearm_length_median_cm": summary_median(fore),
            "camera_forearm_length_sd_cm": summary_sd(fore),
        }
    )
    return out


def evaluate_trial(trial, processed_root, recordings_root):
    m = re.match(r"T(\d+)(?:_|$)", trial.name, flags=re.I)
    if not m:
        return None
    n = int(m.group(1))
    if n not in OVERVIEW_GROUP_BY_N:  # Skip T022 and unrelated recordings
        return None
    subject = trial.parent.name
    out = {
        "subject": subject,
        "trial": trial.name,
        "test_number": n,
        "test_group": OVERVIEW_GROUP_BY_N[n],
        "notes": "",
    }
    issues = []
    emg = read_csv(trial / "emg_processed.csv")
    add_timing(out, "emg", emg)
    if emg:
        activity = [number_or_nan(r.get("activity")) for r in emg]
        out["emg_valid_pct"] = 100 * sum(boolean(r.get("valid")) for r in emg) / len(emg)
        out["emg_activity_median"] = summary_median(activity)
        out["emg_activity_sd"] = summary_sd(activity)
        out["emg_activity_p95"] = summary_percentile(activity, 0.95)
        if out["emg_valid_pct"] < 95:
            issues.append("EMG valid <95% (inspect timestamps)")
    else:
        issues.append("missing EMG processed CSV")
    for sid in (0, 1):
        name = f"imu{sid}"
        rows = read_csv(trial / f"imu_sensor_{sid}_processed.csv")
        add_timing(out, name, rows)
        if not rows:
            issues.append(f"missing IMU{sid} CSV")
            continue
        out[f"{name}_valid_pct"] = 100 * sum(boolean(r.get("valid")) for r in rows) / len(rows)
        out[f"{name}_orientation_valid_pct"] = (
            100 * sum(boolean(r.get("orientation_valid")) for r in rows) / len(rows)
        )
        gyros = [vec3(r.get("gyro")) for r in rows]
        gm = [math.sqrt(sum(v * v for v in g)) for g in gyros if g is not None]
        out[f"{name}_gyro_magnitude_median_dps"] = summary_median(gm)
        accels = [vec3(r.get("accel")) for r in rows]
        am = [math.sqrt(sum(v * v for v in a)) for a in accels if a is not None]
        out[f"{name}_accel_norm_median_g"] = summary_median(am)
        qs = [quaternion(r.get("orientation_quat")) for r in rows]
        qs = [q for q in qs if q is not None]
        out[f"{name}_quat_norm_max_error"] = max(
            (abs(math.sqrt(sum(v * v for v in q)) - 1) for q in qs), default=math.nan
        )
        out[f"{name}_orientation_start_end_deg"] = (
            summary_angle_deg(qs[0], qs[-1]) if len(qs) > 1 else math.nan
        )
        if out[f"{name}_orientation_valid_pct"] < 90:
            issues.append(f"IMU{sid} orientation valid <90%")
    cam = read_csv(trial / "camera_processed.csv")
    add_timing(out, "camera", cam)
    if cam:
        out["camera_arm_valid_pct"] = (
            100
            * sum(
                boolean(load_struct(r.get("arm", "")).get("valid"))
                if isinstance(load_struct(r.get("arm", "")), dict)
                else False
                for r in cam
            )
            / len(cam)
        )
        out["camera_hand_valid_pct"] = (
            100
            * sum(
                boolean(load_struct(r.get("hand", "")).get("tracking_valid"))
                if isinstance(load_struct(r.get("hand", "")), dict)
                else False
                for r in cam
            )
            / len(cam)
        )
    else:
        issues.append("no camera_processed.csv rows (camera may be absent)")
    raw_pose = recordings_root / subject / trial.name / "camera" / "pose.json"
    out.update(camera_raw_geometry(raw_pose))
    for stream in ("emg", "imu0", "imu1", "camera"):
        if out.get(f"{stream}_non_increasing_ts", 0):
            issues.append(f"{stream}: non-increasing timestamps")
    out["notes"] = "; ".join(issues)
    # "REVIEW" flags data completeness, NOT movement accuracy or physical pass/fail.
    out["data_check"] = "REVIEW" if issues else "MEASURED"
    return out


def summarize_trials(rows):
    grouped = defaultdict(list)
    for r in rows:
        grouped[(r["subject"], r["test_group"])].append(r)
    result = []
    for (subject, group), members in sorted(grouped.items()):
        entry = {
            "subject": subject,
            "test_group": group,
            "trials": len(members),
            "trial_numbers": ", ".join(str(x["test_number"]) for x in members),
            "trials_to_review": sum(x["data_check"] == "REVIEW" for x in members),
        }
        for field in (
            "emg_valid_pct",
            "emg_activity_median",
            "imu0_orientation_valid_pct",
            "imu1_orientation_valid_pct",
            "imu0_orientation_start_end_deg",
            "imu1_orientation_start_end_deg",
            "imu0_gyro_magnitude_median_dps",
            "imu1_gyro_magnitude_median_dps",
            "camera_arm_valid_pct",
            "camera_hand_valid_pct",
            "camera_shoulder_z_sd_cm",
            "camera_upper_length_sd_cm",
            "camera_forearm_length_sd_cm",
        ):
            entry[f"median_{field}"] = summary_median(
                [number_or_nan(m.get(field)) for m in members]
            )
        result.append(entry)
    return result


def run_overview(args):
    if not args.processed.is_dir():
        raise ValueError(f"Processed directory not found: {args.processed}")
    trial_dirs = sorted({path.parent for path in args.processed.rglob("emg_processed.csv")})
    if args.subject:
        trial_dirs = [t for t in trial_dirs if t.parent.name == args.subject]
    rows = [
        r
        for t in trial_dirs
        if (r := evaluate_trial(t, args.processed, args.recordings)) is not None
    ]
    if not rows:
        raise ValueError(
            "No mapped T001–T031 trials found. Check --processed/--subject and directory layout."
        )
    write_csv(args.output / "validation_summary.csv", rows)
    write_csv(args.output / "validation_by_group.csv", summarize_trials(rows))
    print(f"Analyzed {len(rows)} trials across {len(set(x['subject'] for x in rows))} subject(s).")
    for row in rows:
        print(
            f"{row['subject']} T{row['test_number']:03d} {row['test_group']:<26} {row['data_check']}"
            + (f" | {row['notes']}" if row["notes"] else "")
        )
    print(f"\nSaved: {args.output / 'validation_summary.csv'}")
    print(f"Saved: {args.output / 'validation_by_group.csv'}")
    print(
        "\nMEASURED means files/timestamps passed basic checks; it does NOT mean sensor accuracy is validated."
    )
    return 0


# EMG export diagnostics


EMG_GROUPS = {
    "mounted_rest": range(4, 7),
    "hand_squeeze": range(7, 10),
    "four_step_arm": range(10, 13),
    "forearm_motion": range(13, 16),
    "sideways_motion": range(16, 19),
    "hand_open_close": range(23, 26),
    "cup_open_grip": range(26, 29),
    "arm_forward_down": range(29, 32),
}
EMG_GROUP_BY_N = {num: group for group, nums in EMG_GROUPS.items() for num in nums}


def numeric_column(rows, key):
    a = []
    for r in rows:
        try:
            a.append(float(r[key]))
        except (KeyError, ValueError, TypeError):
            a.append(float("nan"))
    return np.asarray(a)


def integer_timestamps(rows, key):
    a = []
    for r in rows:
        try:
            a.append(int(r[key]))
        except (KeyError, ValueError, TypeError):
            a.append(-1)
    return np.asarray(a, dtype=np.int64)


def summarize_activity(values):
    x = values[np.isfinite(values)]
    if x.size == 0:
        return float("nan"), float("nan"), float("nan")
    return float(np.median(x)), float(np.std(x)), float(np.percentile(x, 95))


def bins_median(t, v, edges):
    """Median in each time bin, preserving gaps as NaN."""
    ix = np.searchsorted(edges, t, side="right") - 1
    ok = np.isfinite(t) & np.isfinite(v) & (ix >= 0) & (ix < len(edges) - 1)
    out = np.full(len(edges) - 1, np.nan)
    for i in np.unique(ix[ok]):
        out[i] = np.median(v[ok & (ix == i)])
    return out


def lag_estimate(raw_binned, processed_binned, dt=0.01):
    """Descriptive lag maximizing correlation for 0-200 ms (not event latency)."""
    best = (float("-inf"), None)
    # Slow trend/level bias removed by centering each overlapping section.
    for shift in range(0, 21):
        a = raw_binned[:-shift] if shift else raw_binned
        b = processed_binned[shift:] if shift else processed_binned
        ok = np.isfinite(a) & np.isfinite(b)
        if ok.sum() < 30:
            continue
        x = a[ok] - a[ok].mean()
        y = b[ok] - b[ok].mean()
        den = np.linalg.norm(x) * np.linalg.norm(y)
        if den < 1e-12:
            continue
        score = float(x.dot(y) / den)
        if score > best[0]:
            best = (score, shift * dt)
    return best[1], best[0] if best[1] is not None else float("nan")


def analyze_emg(trial, processed_root, output, plot=False):
    processed_path = processed_root / trial.parent.name / trial.name / "emg_processed.csv"
    raw_path = trial / "ble" / "emg.csv"
    proc = read_csv(processed_path)
    raw = read_csv(raw_path)
    m = re.match(r"T(\d+)", trial.name, flags=re.I)
    num = int(m.group(1)) if m else -1
    result = {
        "subject": trial.parent.name,
        "trial": trial.name,
        "number": num,
        "group": EMG_GROUP_BY_N.get(num, "other"),
        "processed_n": len(proc),
        "raw_n": len(raw),
    }
    if not proc:
        result["note"] = "Missing processed EMG"
        return result
    pt = integer_timestamps(proc, "timestamp_ns")
    activity = numeric_column(proc, "activity")
    pvalid = np.asarray([str(r.get("valid", "")).lower() in ("true", "1") for r in proc])
    good = (pt > 0) & np.isfinite(activity) & pvalid
    result["valid_pct"] = round(100 * pvalid.sum() / len(proc), 4)
    result["non_increasing_ts"] = int(np.sum(np.diff(pt) <= 0))
    if not good.any():
        result["note"] = "No valid processed values"
        return result
    start = int(pt[good][0])
    tp = (pt - start).astype(np.float64) * 1e-9
    rest = activity[good & (tp >= 0) & (tp < 1)]
    active = activity[good & (tp >= 1) & (tp <= 8)]
    for name, arr in (("first_1s", rest), ("later_1to8s", active)):
        med, sd, p95 = summarize_activity(arr)
        result[name + "_median"] = round(med, 4)
        result[name + "_sd"] = round(sd, 4)
        result[name + "_p95"] = round(p95, 4)
    med_rest = result["first_1s_median"]
    med_active = result["later_1to8s_median"]
    result["activity_ratio_later_over_first"] = (
        round(med_active / med_rest, 3) if med_rest > 1e-9 else float("nan")
    )
    result["note"] = ""

    raw_t = raw_x = unfiltered = None
    if raw:
        rt = integer_timestamps(raw, "synced_host_monotonic_ns")
        raw_x = numeric_column(raw, "value")
        raw_t = (rt - start).astype(np.float64) * 1e-9
        good_raw = (rt > 0) & np.isfinite(raw_x)
        calib = good_raw & (raw_t >= 0) & (raw_t < 0.5)
        baseline = float(np.mean(raw_x[calib])) if calib.any() else float("nan")
        result["raw_first_half_second_mean"] = round(baseline, 3)
        unfiltered = np.abs(raw_x - baseline)
        # Compare median raw envelope and processed activity on a 10-ms time grid.
        edges = np.arange(0, max(8.01, float(np.nanmax(tp[good])) + 0.02), 0.01)
        rb = bins_median(raw_t, unfiltered, edges)
        pb = bins_median(tp[good], activity[good], edges)
        lag, score = lag_estimate(rb, pb)
        result["envelope_to_ema_lag_ms_heuristic"] = round(lag * 1000, 1) if lag is not None else ""
        result["lag_correlation"] = round(score, 3) if math.isfinite(score) else ""
        # Theoretical time response of our configured EMA tau=50ms.
        result["ema_tau_ms_config"] = 50
        result["ema_10to90_rise_ms_theoretical"] = round(50 * math.log(9), 1)
        if plot:
            fig, axes = plt.subplots(3, 1, figsize=(12, 9), sharex=True)
            # Downsample raw for fast drawing while keeping full dataset for analysis.
            step = max(1, len(raw_x) // 5000)
            axes[0].plot(raw_t[::step], raw_x[::step], linewidth=0.5)
            axes[0].set_ylabel("Raw ADC")
            axes[0].set_title("Raw EMG (display downsampled)")
            axes[1].plot(edges[:-1] + 0.005, rb, linewidth=0.9)
            axes[1].set_ylabel("|ADC - baseline|")
            axes[1].set_title("Unfiltered activity (10ms bin median)")
            axes[2].plot(tp[good], activity[good], linewidth=0.8, label="Processed EMA")
            axes[2].plot(
                edges[:-1] + 0.005, rb, linewidth=0.9, alpha=0.5, label="Raw abs, 10ms median"
            )
            axes[2].set_ylabel("Activity [ADC]")
            axes[2].set_title("EMA response and signal timing")
            axes[2].legend()
            for ax in axes:
                ax.grid(alpha=0.3)
                ax.axvspan(0, 1, color="gray", alpha=0.08)
                ax.set_xlim(0, 8)
            axes[-1].set_xlabel("Time from first valid EMG sample [s]")
            fig.suptitle(f"{trial.parent.name} / {trial.name} — {result['group']}")
            fig.tight_layout()
            fig.savefig(output / f"{trial.parent.name}_{trial.name}_emg.png", dpi=140)
            plt.close(fig)
    else:
        result["note"] = "Raw BLE emg.csv missing: response analysis unavailable"
    return result


def run_emg(args):
    recordings = args.recordings
    output = args.output
    output.mkdir(parents=True, exist_ok=True)
    trials = sorted({p.parent.parent for p in recordings.rglob("ble/emg.csv")})
    trials = [
        t
        for t in trials
        if re.match(r"T(\d+)", t.name, re.I)
        and int(re.match(r"T(\d+)", t.name, re.I).group(1)) in EMG_GROUP_BY_N
        and (args.subject is None or t.parent.name == args.subject)
    ]
    if not trials:
        raise ValueError(f"No matching EMG trials under {recordings}")
    results = [analyze_emg(t, args.processed, output, plot=args.plot) for t in trials]
    path = output / "emg_diagnostics.csv"
    write_csv(path, results)
    print(f"Analyzed {len(results)} EMG recordings:")
    for r in results:
        print(
            f"{r['trial'][:4]} {r['group']:19s} "
            f"valid={r.get('valid_pct', float('nan')):.3f}% "
            f"activity ratio={r.get('activity_ratio_later_over_first', float('nan')):.2f} "
            f"lag≈{r.get('envelope_to_ema_lag_ms_heuristic', 'n/a')}ms "
            f"{r.get('note', '')}"
        )
    print("\nImportant: activity during movement is NOT proof of motion artifact.")
    print("EMA response lag is a descriptive correlation estimate, not physiological latency.")
    print(f"Saved: {path}")
    if args.plot:
        print(f"Saved graphs under: {output}")


# IMU export diagnostics


IMU_GROUPS = {
    "table_stationary": range(1, 4),
    "mounted_stationary": range(4, 7),
    "four_step_movement": range(10, 13),
    "forearm_90deg": range(13, 16),
    "sideways_90deg": range(16, 19),
    "arm_forward_down": range(29, 32),
}
IMU_GROUP_BY_N = {n: g for g, ns in IMU_GROUPS.items() for n in ns}
IMU_STATIONARY = {"table_stationary", "mounted_stationary"}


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


def analyze_imu(trial, sid, processed_root):
    processed = processed_root / trial.parent.name / trial.name / f"imu_sensor_{sid}_processed.csv"
    proc = read_csv(processed)
    raw_rows = read_csv(trial / "ble" / "imu.csv")
    raw = [r for r in raw_rows if str(r.get("sensor", "")).strip() == str(sid)]
    n = int(re.match(r"T(\d+)", trial.name, re.I).group(1))
    group = IMU_GROUP_BY_N[n]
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
    ts = integer_timestamps(proc, "timestamp_ns")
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
    raw_t = integer_timestamps(raw, "synced_host_monotonic_ns")
    raw_gyro = (
        np.column_stack([numeric_column(raw, f"gyro_{ax}") for ax in "xyz"])
        if raw
        else np.empty((0, 3))
    )
    raw_acc = (
        np.column_stack([numeric_column(raw, f"accel_{ax}") for ax in "xyz"])
        if raw
        else np.empty((0, 3))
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
    if group not in IMU_STATIONARY:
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


def save_imu_plot(trial, sensor_data, dest):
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


def run_imu(args):
    root = args.recordings
    if not root.is_dir():
        raise ValueError(f"Recordings directory not found: {root}")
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
            if not trial.is_dir() or not m or int(m.group(1)) not in IMU_GROUP_BY_N:
                continue
            plot_data = {}
            for sid in (0, 1):
                row, data = analyze_imu(trial, sid, args.processed)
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
                save_imu_plot(
                    trial, plot_data, args.output / f"{subject.name}_{trial.name}_imu.png"
                )
    if not all_rows:
        print("No recognized trials found. Expected T001_... etc. under outputs/recordings/S100/.")
        return 1
    out = args.output
    write_csv(out / "imu_diagnostics.csv", all_rows)
    write_csv(out / "imu_by_group.csv", group_report(all_rows))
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


# Shoulder stabilization


SHOULDER_TRIALS = (
    "T004",
    "T005",
    "T006",
    "T010",
    "T011",
    "T012",
    "T013",
    "T014",
    "T015",
    "T016",
    "T017",
    "T018",
    "T019",
    "T020",
    "T021",
    "T029",
    "T030",
    "T031",
)
SHOULDER_COLORS = {
    "raw": "#959eaf",
    "original": "#4964a0",
    "limited": "#007d70",
    "fixed": "#ab591e",
}


def distance(a, b):
    return math.dist(a, b) if a is not None and b is not None else math.nan


def finite_stats(values):
    finite = [value for value in values if math.isfinite(value)]
    return (
        len(finite),
        median(finite) if finite else None,
        pstdev(finite) if len(finite) >= 2 else None,
    )


def analyze_shoulder(trial, config, output):
    inputs = trial / "camera" / "pose.json"
    payload, original = process_camera(inputs, replace(config, shoulder_mode="original"))
    if not original:
        raise ValueError(f"{inputs}: no matched camera frames")
    streams = {"original": [s.arm for s in original]}
    for mode in ("limited", "fixed"):
        _, states = process_camera(inputs, replace(config, shoulder_mode=mode))
        streams[mode] = [s.arm for s in states]

    origin = get_trial_start(trial)
    times = _sec([s.timestamp_ns for s in original], origin)
    label = f"{trial.parent.name}_{trial.name.split('_')[0]}"
    reference = streams["limited"][0].shoulder_reference
    poses, _ = index_camera_frames(payload.get("data", []))
    raw = {name: [] for name in ("shoulder", "elbow", "wrist")}
    side = payload.get("side") or "left"
    for state in original:
        points = poses[state.timestamp_ns].get("keypoints_camera_m") or {}
        for name in raw:
            raw[name].append(VisionProcessor._point(points.get(f"{side}_{name}")))
    shoulders = {
        "raw": raw["shoulder"],
        **{mode: [arm.shoulder for arm in arms] for mode, arms in streams.items()},
    }
    lengths = {
        "raw": (
            [distance(a, b) for a, b in zip(raw["shoulder"], raw["elbow"], strict=False)],
            [distance(a, b) for a, b in zip(raw["elbow"], raw["wrist"], strict=False)],
        ),
        **{
            mode: (
                [distance(arm.shoulder, arm.elbow) if arm.valid else math.nan for arm in arms],
                [
                    distance(arm.elbow, arm.wrist) if arm.elbow and arm.wrist else math.nan
                    for arm in arms
                ],
            )
            for mode, arms in streams.items()
        },
    }

    fig, axes = plt.subplots(8, 1, figsize=(12, 14), sharex=True, layout="constrained")
    gap = config.max_tracking_gap_s
    for mode, points in shoulders.items():
        name = "Original EMA" if mode == "original" else mode.title()
        for i in range(3):
            values = [point[i] * 100 if point is not None else math.nan for point in points]
            plot_samples(
                axes[i], times, values, max_gap_s=gap, label=name, color=SHOULDER_COLORS[mode]
            )
            axes[i].set_ylabel(f"Shoulder {'XYZ'[i]} [cm]")
        plot_samples(
            axes[3],
            times,
            [100 * distance(point, reference) for point in points],
            max_gap_s=gap,
            color=SHOULDER_COLORS[mode],
        )
        for i, series in enumerate(lengths[mode]):
            plot_samples(
                axes[4 + i],
                times,
                [100 * length for length in series],
                max_gap_s=gap,
                color=SHOULDER_COLORS[mode],
            )
    axes[0].legend(ncol=4)
    axes[3].set_ylabel("From reference [cm]")
    if reference is not None:
        axes[3].axhline(
            config.shoulder_max_displacement_m * 100,
            color="#565e66",
            linestyle=":",
            label="Output limit",
        )
        if config.shoulder_boundary_tolerance_m > 0:
            axes[3].axhspan(
                config.shoulder_max_displacement_m * 100,
                (config.shoulder_max_displacement_m + config.shoulder_boundary_tolerance_m) * 100,
                color="#dad6eb",
                alpha=0.55,
                label="Raw input tolerance",
            )
        axes[3].legend()
    axes[4].set_ylabel("Shoulder to elbow [cm]")
    axes[5].set_ylabel("Elbow to wrist [cm]")
    limited = streams["limited"]
    elbow_angles = {
        "raw": [arm.elbow_angle_raw for arm in streams["original"]],
        **{mode: [arm.elbow_angle for arm in arms] for mode, arms in streams.items()},
    }
    for mode, values in elbow_angles.items():
        plot_samples(
            axes[6],
            times,
            [v if v is not None else math.nan for v in values],
            max_gap_s=gap,
            label=mode.title(),
            color=SHOULDER_COLORS[mode],
        )
    for source, marker in (("substituted_shoulder", "."), ("bounded_shoulder", "x")):
        derived = [
            (t, arm.elbow_angle)
            for t, arm in zip(times, limited, strict=False)
            if arm.elbow_angle_source == source
        ]
        if derived:
            t_derived, a_derived = zip(*derived, strict=False)
            axes[6].scatter(
                t_derived,
                a_derived,
                marker=marker,
                color=SHOULDER_COLORS["limited"],
                label=source.replace("_", " ").capitalize(),
                zorder=5,
            )
    axes[6].set_ylabel("Elbow flexion [°]")
    axes[6].legend(ncol=3, loc="best")
    flags = (
        ("Invalid measurement", [not arm.shoulder_measurement_valid for arm in limited], "#747b8a"),
        ("Rejected", [arm.shoulder_rejected for arm in limited], "#b23c3c"),
        ("Substituted", [arm.shoulder_substituted for arm in limited], SHOULDER_COLORS["limited"]),
        ("Bounded near limit", [arm.shoulder_bounded for arm in limited], "#4146a3"),
        ("Persistent deviation", [arm.shoulder_persistent_deviation for arm in limited], "#7952a2"),
    )
    for level, (_, mask, color) in enumerate(flags):
        marked = [t for t, flag in zip(times, mask, strict=False) if flag]
        axes[7].scatter(marked, [level] * len(marked), color=color, marker="x")
    axes[7].set(
        yticks=range(len(flags)),
        yticklabels=[flag[0] for flag in flags],
        ylim=(-0.5, len(flags) - 0.5),
        xlabel="Time from trial start [s]",
    )
    tracking_gaps = [(a, b) for a, b in zip(times, times[1:], strict=False) if b - a > gap]
    for ax in axes:
        for a, b in tracking_gaps:
            ax.axvspan(a, b, color="#dbb594", alpha=0.3, linewidth=0)
        ax.grid(alpha=0.22)
    title = f"{label} · Shoulder stabilization"
    if reference is None:
        title += " · no stationary reference available"
    fig.suptitle(title)
    fig.savefig(output / f"{label}_shoulder.png", dpi=145)
    plt.close(fig)

    summary = []
    for mode, points in shoulders.items():
        arms = streams.get(mode)
        record = {
            "trial": label,
            "mode": mode,
            "reference_xyz_m": reference or "",
            "matched_frames": len(original),
            "tracking_gaps": len(tracking_gaps),
            "invalid_shoulder_measurements": sum(
                not arm.shoulder_measurement_valid for arm in limited
            ),
            "elbow_angle_n": sum(angle is not None for angle in elbow_angles[mode]),
        }
        if arms is not None:
            record.update(
                arm_valid=sum(arm.valid for arm in arms),
                substituted=sum(arm.shoulder_substituted for arm in arms),
                bounded=sum(arm.shoulder_bounded for arm in arms),
                rejected=sum(arm.shoulder_rejected for arm in arms),
                persistent=sum(arm.shoulder_persistent_deviation for arm in arms),
                elbow_angle_from_substitution_n=sum(
                    arm.elbow_angle_source == "substituted_shoulder" for arm in arms
                ),
                elbow_angle_from_bounded_n=sum(
                    arm.elbow_angle_source == "bounded_shoulder" for arm in arms
                ),
            )
        for name, values in (
            ("deviation", [distance(p, reference) for p in points]),
            ("upper_arm", lengths[mode][0]),
            ("forearm", lengths[mode][1]),
        ):
            count, centre, spread = finite_stats(values)
            record.update({f"{name}_n": count, f"{name}_median_m": centre, f"{name}_sd_m": spread})
        summary.append(record)
    return summary


def run_shoulder(args):
    base = args.recordings / args.subject
    trials = [
        trial
        for trial in sorted(base.glob("T*"))
        if trial.name.split("_")[0] in args.trials and (trial / "camera" / "pose.json").is_file()
    ]
    absent = sorted(set(args.trials) - {trial.name.split("_")[0] for trial in trials})
    if not trials:
        raise ValueError(f"No matching camera recordings under {base}")
    if absent:
        print("Camera recordings unavailable: " + ", ".join(absent))
    config = VisionConfig(
        shoulder_reference_window_s=args.window,
        shoulder_max_displacement_m=args.limit,
        shoulder_boundary_tolerance_m=args.boundary_tolerance,
    )
    args.output.mkdir(parents=True, exist_ok=True)
    records = []
    for trial in trials:
        try:
            records.extend(analyze_shoulder(trial, config, args.output))
        except ValueError as exc:
            print(f"Skipped {trial.name}: {exc}")
    if not records:
        raise ValueError("No camera comparisons generated")
    write_csv(args.output / "shoulder_metrics.csv", records)
    print(f"Saved {len(records) // 4} figures to {args.output}")


# Standalone camera geometry


def load_records(path: Path):
    raw = path.read_text(encoding="utf-8-sig").strip()
    try:
        data = json.loads(raw)
    except json.JSONDecodeError:
        data = [json.loads(line) for line in raw.splitlines() if line.strip()]
    if isinstance(data, list):
        return data
    if isinstance(data, dict):
        batches = [
            data[key]
            for key in ("data", "frames", "observations", "records", "samples", "pose")
            if isinstance(data.get(key), list) and data[key]
        ]
        for batch in batches:
            if any(find_metric_points(frame) for frame in batch):
                return batch
        return batches[0] if batches else [data]
    raise ValueError("Unexpected pose.json structure")


def descend_records(item):
    yield item
    if isinstance(item, dict):
        for key in ("sample", "observation", "pose", "result", "data"):
            nested = item.get(key)
            if isinstance(nested, dict):
                yield from descend_records(nested)


def as_xyz(value):
    if isinstance(value, dict):
        if all(k in value for k in ("x", "y", "z")):
            xyz = [value["x"], value["y"], value["z"]]
        elif all(k in value for k in ("x_m", "y_m", "z_m")):
            xyz = [value["x_m"], value["y_m"], value["z_m"]]
        else:
            return None
    elif isinstance(value, (list, tuple)) and len(value) >= 3:
        xyz = value[:3]
    else:
        return None
    try:
        xyz = np.asarray(xyz, dtype=float)
        return xyz if np.isfinite(xyz).all() else None
    except (ValueError, TypeError):
        return None


def find_metric_points(record):
    for obj in descend_records(record):
        if not isinstance(obj, dict):
            continue
        for key in ("keypoints_camera_m", "camera_points_m", "camera_xyz_m", "keypoints_3d_m"):
            points = obj.get(key)
            if isinstance(points, dict):
                return points
    return None


def get_point(points, side, part):
    for name in (f"{side}_{part}", f"{part}_{side}", part):
        if name in points:
            return as_xyz(points[name])
    return None


def timestamp_ns(record):
    for obj in descend_records(record):
        if not isinstance(obj, dict):
            continue
        for key in (
            "host_monotonic_ns",
            "timestamp_ns",
            "frame_timestamp_ns",
            "synced_host_monotonic_ns",
        ):
            val = obj.get(key)
            if val is not None:
                try:
                    return int(val)
                except (ValueError, TypeError):
                    pass
    return None


def robust_median(values):
    return np.nanmedian(values, axis=0)


def diagnose_pose(pose, *, side=None, threshold_cm=5.0, output=None):
    records = load_records(pose)
    candidates = []
    for i, record in enumerate(records):
        if not isinstance(record, dict):
            continue
        points = find_metric_points(record)
        if not points:
            continue
        candidates.append((i, record, points))

    if not candidates:
        raise ValueError(
            "No metric 3D points found. Expected 'keypoints_camera_m' (or equivalent) "
            "in pose.json. Pixel [x,y,depth_m] is NOT suitable for segment lengths. "
            "Share one anonymized pose.json frame to adapt the parser."
        )

    scores = {}
    for candidate_side in ("left", "right"):
        scores[candidate_side] = sum(
            all(
                get_point(points, candidate_side, part) is not None
                for part in ("shoulder", "elbow", "wrist")
            )
            for _, _, points in candidates
        )
    side = side or max(scores, key=scores.get)

    valid_rows = []
    for i, record, points in candidates:
        xyz = [get_point(points, side, part) for part in ("shoulder", "elbow", "wrist")]
        if all(p is not None for p in xyz):
            valid_rows.append((i, timestamp_ns(record), *xyz))

    if len(valid_rows) < 2:
        raise ValueError(f"Too few complete 3D arm frames on side={side}. Counts: {scores}")

    indices = np.array([row[0] for row in valid_rows])
    timestamps = [row[1] for row in valid_rows]
    if all(t is not None for t in timestamps) and all(
        b > a for a, b in zip(timestamps, timestamps[1:], strict=False)
    ):
        t = (np.array(timestamps, dtype=np.float64) - timestamps[0]) * 1e-9
        x_label = "Time from first valid frame [s]"
    else:
        t = indices.astype(float)
        x_label = "Frame index (timestamps missing or invalid)"

    shoulder = np.stack([row[2] for row in valid_rows])
    elbow = np.stack([row[3] for row in valid_rows])
    wrist = np.stack([row[4] for row in valid_rows])
    shoulder_ref = robust_median(shoulder)
    shoulder_delta_cm = (shoulder - shoulder_ref) * 100
    upper_cm = np.linalg.norm(elbow - shoulder, axis=1) * 100
    fore_cm = np.linalg.norm(wrist - elbow, axis=1) * 100
    shoulder_step_cm = np.linalg.norm(np.diff(shoulder, axis=0), axis=1) * 100
    upper_step_cm = np.abs(np.diff(upper_cm))
    fore_step_cm = np.abs(np.diff(fore_cm))
    # Do not confuse nonconsecutive valid frames with adjacent-frame jumps.
    contiguous = np.diff(indices) == 1
    jumps = np.flatnonzero((shoulder_step_cm > threshold_cm) & contiguous) + 1

    print(f"Input: {pose}")
    print(f"Arm: {side} | complete metric frames: {len(valid_rows)} / {len(records)}")
    print(f"Shoulder reference median [m]: {shoulder_ref.round(3).tolist()}")
    print(
        f"Upper-arm length median [cm]: {np.median(upper_cm):.1f} "
        f"(range {np.min(upper_cm):.1f}-{np.max(upper_cm):.1f})"
    )
    print(
        f"Forearm length median [cm]: {np.median(fore_cm):.1f} "
        f"(range {np.min(fore_cm):.1f}-{np.max(fore_cm):.1f})"
    )
    print(f"Adjacent shoulder jumps > {threshold_cm:g} cm: {len(jumps)}")
    for j in jumps[:15]:
        print(
            f"  t={t[j]:.3f} ({x_label}): shoulder step {shoulder_step_cm[j - 1]:.1f} cm, "
            f"upper length step {upper_step_cm[j - 1]:.1f} cm, "
            f"forearm length step {fore_step_cm[j - 1]:.1f} cm"
        )
    if len(jumps) > 15:
        print(f"  ... {len(jumps) - 15} more")

    fig, axes = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
    for k, name in enumerate(("X", "Y", "Z")):
        axes[0].plot(t, shoulder_delta_cm[:, k], label=f"Shoulder Δ{name}")
    axes[0].axhline(0, color="gray", linewidth=0.8)
    axes[0].set_ylabel("Position vs median [cm]")
    axes[0].set_title("Shoulder position relative to constant median reference")
    axes[0].legend(ncol=3)

    axes[1].plot(t, upper_cm, label="Shoulder–Elbow")
    axes[1].plot(t, fore_cm, label="Elbow–Wrist")
    axes[1].set_ylabel("Estimated segment length [cm]")
    axes[1].set_title("Segment length consistency (should be nearly constant)")
    axes[1].legend()

    # Use NaNs for missing/nonconsecutive interframe steps.
    sh = np.where(contiguous, shoulder_step_cm, np.nan)
    up = np.where(contiguous, upper_step_cm, np.nan)
    axes[2].plot(t[1:], sh, label="Shoulder 3D step")
    axes[2].plot(t[1:], up, label="Upper-arm length step")
    axes[2].axhline(
        threshold_cm,
        color="gray",
        linestyle="--",
        linewidth=1,
        label=f"Shoulder threshold {threshold_cm:g} cm",
    )
    for ax in axes:
        for j in jumps:
            ax.axvline(t[j], alpha=0.15, color="red")
        ax.grid(True, alpha=0.3)
    axes[2].set_ylabel("Step magnitude [cm]")
    axes[2].set_xlabel(x_label)
    axes[2].legend()
    fig.suptitle(f"AURORA camera geometry diagnostics — {side} arm")
    fig.tight_layout()

    if output is None:
        plt.show()
    else:
        output.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output, dpi=160)
        print(f"Saved: {output}")
    plt.close(fig)


# Filter parameter comparisons


TAUS = (0.02, 0.05, 0.10, 0.20)
ALPHAS = (0.05, 0.10, 0.20, 0.40)
FILTER_COLORS = ("#007e87", "#d96a18", "#6c53a4", "#329558")
CURRENT_COLOR = "#191f29"
RAW_COLOR = "#a3a6ae"


def relative_timestamps(rows, origin):
    return np.asarray(_sec([int(row["synced_host_monotonic_ns"]) for row in rows], origin))


def as_values(values):
    return np.asarray([value if value is not None else np.nan for value in values])


def sample_percentile(values, q):
    finite = values[np.isfinite(values)]
    return float(np.percentile(finite, q)) if finite.size else np.nan


def spread(values):
    return float(np.std(values)) if values.size else np.nan


def ratio(a, b):
    return a / b if np.isfinite(b) and b > 0 else np.nan


def lag_metrics(t, raw, filtered, step_s):
    """Estimate relative filter delay on matching populated time bins."""
    if len(t) < 2:
        return np.nan, np.nan
    bins = np.rint((t - t.min()) / step_s).astype(int)
    if bins.max() > 100_000:
        return np.nan, np.nan

    def mean_by_bin(signal):
        valid = np.isfinite(signal)
        sums = np.bincount(bins[valid], weights=signal[valid], minlength=bins.max() + 1)
        n = np.bincount(bins[valid], minlength=len(sums))
        return np.divide(sums, n, out=np.full_like(sums, np.nan), where=n > 0)

    raw_bins, filtered_bins = mean_by_bin(raw), mean_by_bin(filtered)
    best = (-np.inf, np.nan)
    for shift in range(min(round(0.5 / step_s), len(raw_bins) - 1) + 1):
        a = raw_bins[: len(raw_bins) - shift]
        b = filtered_bins[shift:]
        valid = np.isfinite(a) & np.isfinite(b)
        if valid.sum() < max(30, np.isfinite(raw_bins).sum() // 2):
            continue
        a, b = a[valid], b[valid]
        if a.std() < 1e-12 or b.std() < 1e-12:
            continue
        correlation = float(np.corrcoef(a, b)[0, 1])
        if correlation > best[0]:
            best = (correlation, shift * step_s * 1000)
    return (best[1], best[0]) if np.isfinite(best[0]) else (np.nan, np.nan)


def style(i, setting, current):
    return {
        "color": CURRENT_COLOR if setting == current else FILTER_COLORS[i],
        "linewidth": 1.8 if setting == current else 1.1,
        "zorder": 4 if setting == current else 3,
    }


def emg_comparison(
    rows,
    origin,
    label,
    dest,
    *,
    xlabel="Time from trial start [s]",
    sampling_rate_hz=DEFAULT_EMG_SAMPLING_RATE,
):
    t = relative_timestamps(rows, origin)
    calibration = _first_window(rows, PREVIEW_CALIBRATION_S)
    baseline = sum(float(r["value"]) for r in calibration) / len(calibration)
    adc = np.asarray([float(r["value"]) for r in rows])
    raw = np.abs(adc - baseline)
    rest = (t >= t[0]) & (t < t[0] + PREVIEW_CALIBRATION_S)
    # Select an exploratory active set once from a 100-ms raw envelope.
    step = 0.1
    bins = np.floor((t - t.min()) / step).astype(int)
    counts = np.bincount(bins)
    envelopes = np.bincount(bins, weights=raw)
    envelopes = np.divide(envelopes, counts, out=np.zeros_like(envelopes), where=counts > 0)[bins]
    active = (
        ~rest
        & (envelopes > sample_percentile(envelopes[rest], 95))
        & (envelopes >= sample_percentile(envelopes[~rest], 75))
    )
    fig, ax = plt.subplots(figsize=(12, 4.6), layout="constrained")
    gap = max(EMGConfig().max_sample_gap, 3 / sampling_rate_hz)
    plot_samples(
        ax,
        t,
        raw,
        max_gap_s=gap,
        label="Unfiltered |ADC − baseline|",
        color=RAW_COLOR,
        alpha=0.46,
        linewidth=0.65,
    )
    metrics = []
    for i, tau in enumerate(TAUS):
        states = process_emg(
            rows, EMGConfig(activity_tau=tau, sampling_rate=sampling_rate_hz, max_sample_gap=gap)
        )
        filtered = as_values(s.activity for s in states)
        current = EMGConfig().activity_tau
        curve = f"τ = {tau:.2f} s" + (" (current)" if tau == current else "")
        plot_samples(ax, t, filtered, max_gap_s=gap, label=curve, **style(i, tau, current))
        valid = np.isfinite(filtered)
        peak = sample_percentile(filtered, 99)
        lag, score = lag_metrics(t, np.where(valid, raw, np.nan), filtered, 0.01)
        metrics.append(
            {
                "trial": label,
                "stream": "EMG",
                "tau_s": tau,
                "valid_n": int(valid.sum()),
                "baseline_adc": baseline,
                "emg_sampling_rate_hz": sampling_rate_hz,
                "clipped_pct": 100 * np.mean((adc <= 2) | (adc >= 4093)),
                "rest_std_adc": spread(filtered[valid & rest]),
                "raw_rest_std_adc": spread(raw[valid & rest]),
                "raw_peak_p99_adc": sample_percentile(raw[valid], 99),
                "filtered_peak_p99_adc": peak,
                "peak_p99_attenuation_pct": 100
                * (1 - ratio(peak, sample_percentile(raw[valid], 99))),
                "relative_delay_ms": lag,
                "delay_correlation": score,
                "active_proxy_count": int(np.sum(valid & active)),
                "active_proxy_std_adc": spread(filtered[valid & active]),
                "active_proxy_rest_median_ratio": ratio(
                    sample_percentile(filtered[active], 50), sample_percentile(filtered[rest], 50)
                ),
            }
        )
    ax.axvspan(t[0], t[0] + PREVIEW_CALIBRATION_S, color="#e0e5ec", alpha=0.55, label="Calibration")
    ax.set(title=f"{label} · EMG EMA comparison", xlabel=xlabel, ylabel="Activity [ADC steps]")
    ax.legend(ncol=3)
    ax.grid(alpha=0.22)
    fig.savefig(dest / f"{label}_emg.png", dpi=150)
    plt.close(fig)
    return metrics


def angular_distance(states):
    values = np.asarray([s.orientation_quat or (np.nan,) * 4 for s in states])
    valid = np.isfinite(values).all(axis=1)
    if not valid.any():
        return np.full(len(states), np.nan)
    initial = values[valid][0]
    return np.degrees(2 * np.arccos(np.clip(np.abs(values @ initial), 0, 1)))


def vectors(rows, prefix):
    return np.asarray([[float(row[f"{prefix}_{axis}"]) for axis in "xyz"] for row in rows])


def vector_spread(values):
    return float(np.std(values, axis=0).mean()) if len(values) else np.nan


def imu_comparison(
    rows,
    origin,
    label,
    dest,
    *,
    xlabel="Time from trial start [s]",
    sensor_labels=IMU_SENSOR_LABELS,
):
    sweep = {alpha: process_imus(rows, IMUConfig(smoothing_alpha=alpha)) for alpha in ALPHAS}
    by_sensor = sweep[ALPHAS[0]][0]
    sensors = sorted(by_sensor)
    fig, axes = plt.subplots(
        7,
        len(sensors),
        figsize=(6.8 * len(sensors), 14),
        sharex=True,
        squeeze=False,
        layout="constrained",
    )
    metrics = []
    gap = IMUConfig().max_sample_gap
    for column, sid in enumerate(sensors):
        raw = by_sensor[sid]
        t = relative_timestamps(raw, origin)
        rest = (t >= t[0]) & (t < t[0] + PREVIEW_CALIBRATION_S)
        raw_accel, raw_gyro = vectors(raw, "accel"), vectors(raw, "gyro")
        calibration = _first_window(raw, PREVIEW_CALIBRATION_S)
        raw_gyro -= vectors(calibration, "gyro").mean(axis=0)
        rest_accel = raw_accel[rest].mean(axis=0)
        raw_gyro_norm = np.linalg.norm(raw_gyro, axis=1)
        raw_accel_change = np.linalg.norm(raw_accel - rest_accel, axis=1)
        for j in range(3):
            plot_samples(
                axes[j, column],
                t,
                raw_gyro[:, j],
                max_gap_s=gap,
                label="Raw − bias",
                color=RAW_COLOR,
            )
            plot_samples(
                axes[j + 3, column], t, raw_accel[:, j], max_gap_s=gap, label="Raw", color=RAW_COLOR
            )
            axes[j, column].set_ylabel(f"Gyro {'XYZ'[j]} [°/s]")
            axes[j + 3, column].set_ylabel(f"Accel {'XYZ'[j]} [g]")
        for i, alpha in enumerate(ALPHAS):
            states = sweep[alpha][1][sid]
            gyro = np.asarray([s.gyro or (np.nan,) * 3 for s in states])
            accel = np.asarray([s.accel or (np.nan,) * 3 for s in states])
            angle = angular_distance(states)
            # Absolute heading restarts after timing gaps or invalid samples.
            # Only the first contiguous orientation segment has a shared origin.
            valid = np.flatnonzero(np.isfinite(angle))
            if len(valid):
                segment_breaks = np.flatnonzero((np.diff(valid) > 1) | (np.diff(t[valid]) > gap))
                if len(segment_breaks):
                    angle[valid[segment_breaks[0]] + 1 :] = np.nan
            current = IMUConfig().smoothing_alpha
            curve = f"α = {alpha:.2f}" + (" (current)" if alpha == current else "")
            for j in range(3):
                plot_samples(
                    axes[j, column],
                    t,
                    gyro[:, j],
                    max_gap_s=gap,
                    label=curve,
                    **style(i, alpha, current),
                )
                plot_samples(
                    axes[j + 3, column],
                    t,
                    accel[:, j],
                    max_gap_s=gap,
                    label=curve,
                    **style(i, alpha, current),
                )
            plot_samples(
                axes[6, column], t, angle, max_gap_s=gap, label=curve, **style(i, alpha, current)
            )
            gyro_norm = np.linalg.norm(gyro, axis=1)
            accel_change = np.linalg.norm(accel - rest_accel, axis=1)
            good = np.isfinite(gyro_norm)
            gyro_lag, gyro_score = lag_metrics(
                t, np.where(good, raw_gyro_norm, np.nan), gyro_norm, 0.01
            )
            accel_lag, accel_score = lag_metrics(
                t, np.where(good, raw_accel_change, np.nan), accel_change, 0.01
            )
            valid_angle = angle[np.isfinite(angle)]
            raw_gyro_peak = sample_percentile(raw_gyro_norm[good], 99)
            raw_accel_peak = sample_percentile(raw_accel_change[good], 99)
            metrics.append(
                {
                    "trial": label,
                    "stream": f"IMU{sid}",
                    "alpha": alpha,
                    "valid_n": int(good.sum()),
                    "rest_gyro_axis_std_dps": vector_spread(gyro[good & rest]),
                    "raw_rest_gyro_axis_std_dps": vector_spread(raw_gyro[good & rest]),
                    "rest_accel_axis_std_g": vector_spread(accel[good & rest]),
                    "raw_rest_accel_axis_std_g": vector_spread(raw_accel[good & rest]),
                    "raw_gyro_peak_p99_dps": raw_gyro_peak,
                    "gyro_peak_p99_dps": sample_percentile(gyro_norm, 99),
                    "gyro_peak_p99_attenuation_pct": 100
                    * (1 - ratio(sample_percentile(gyro_norm, 99), raw_gyro_peak)),
                    "accel_change_peak_p99_attenuation_pct": 100
                    * (1 - ratio(sample_percentile(accel_change, 99), raw_accel_peak)),
                    "gyro_relative_delay_ms": gyro_lag,
                    "gyro_delay_correlation": gyro_score,
                    "accel_relative_delay_ms": accel_lag,
                    "accel_delay_correlation": accel_score,
                    "rest_max_orientation_change_deg": sample_percentile(angle[rest], 100),
                    "max_rotation_from_initial_deg": sample_percentile(angle, 100),
                    "final_orientation_difference_deg": angle[-1],
                    "last_same_segment_from_initial_deg": valid_angle[-1]
                    if valid_angle.size
                    else np.nan,
                    "orientation_segment_reaches_end": bool(np.isfinite(angle[-1])),
                }
            )
        axes[0, column].set_title(sensor_labels.get(sid, f"IMU {sid}"))
        axes[0, column].legend(ncol=3, fontsize=8)
        axes[6, column].set(ylabel="Rotation from initial [°]", xlabel=xlabel)
        for ax in axes[:, column]:
            ax.grid(alpha=0.22)
    fig.suptitle(f"{label} · IMU EMA comparison")
    fig.savefig(dest / f"{label}_imu.png", dpi=140)
    plt.close(fig)
    return metrics


def write_csv(path, rows):
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def select_trials(root, subject, ids, stream):
    base = root / subject
    selected = []
    for trial_id in ids:
        matches = [
            p
            for p in sorted(base.glob(trial_id + "*"))
            if p.name.split("_")[0] == trial_id and (p / "ble" / f"{stream}.csv").is_file()
        ]
        if len(matches) != 1:
            raise ValueError(
                f"{base}/{trial_id}: expected one recording with {stream}.csv, found {len(matches)}"
            )
        selected.append(matches[0])
    return selected


def compare_capture_windows(capture, output):
    """Compare three intervals of a continuous BLE recording with no trial metadata."""
    data = {stream: load_csv(capture / f"{stream}.csv") for stream in ("emg", "imu")}
    if not all(data.values()):
        raise ValueError(f"{capture}: expected non-empty BLE CSV files")
    start = max(int(rows[0]["synced_host_monotonic_ns"]) for rows in data.values())
    metrics = []
    for offset in (0, 8, 16):
        begin = start + offset * 1_000_000_000
        end = begin + 8_000_000_000
        label = f"{capture.name}_W{offset:02d}"
        for stream, compare in (("emg", emg_comparison), ("imu", imu_comparison)):
            rows = [r for r in data[stream] if begin <= int(r["synced_host_monotonic_ns"]) < end]
            if not rows or int(rows[-1]["synced_host_monotonic_ns"]) < end - 500_000_000:
                raise ValueError(
                    f"{capture}: {stream} does not cover window {offset}–{offset + 8} s"
                )
            output_rows = compare(rows, begin, label, output, xlabel="Time from window start [s]")
            for record in output_rows:
                record["capture_window_start_s"] = offset
                record["capture_window_end_s"] = offset + 8
            metrics.extend(output_rows)
    return metrics


def read_hardware_test(path, stream):
    """Adapt older serial CSVs using their recorded device ticks and units."""
    with path.open(newline="", encoding="utf-8-sig") as file:
        rows = list(csv.DictReader(file, delimiter=";"))
    if stream == "emg":
        return [
            {"synced_host_monotonic_ns": str(int(r["timestamp_us"]) * 1000), "value": r["emg_raw"]}
            for r in rows
            if r.get("timestamp_us") and r.get("emg_raw")
        ]
    data = []
    for sid, prefix in enumerate(("imu1", "imu2")):
        for r in rows:
            stamp = r.get(f"{prefix}_timestamp_us")
            columns = {
                f"{kind}_{axis}": r.get(f"{prefix}_{name}{axis}")
                for kind, name in (("accel", "a"), ("gyro", "g"))
                for axis in "xyz"
            }
            if stamp and all(columns.values()):
                data.append(
                    {
                        "sensor": str(sid),
                        "synced_host_monotonic_ns": str(int(stamp) * 1000),
                        **{key: float(value) / 1000 for key, value in columns.items()},
                    }
                )
    return data


def compare_hardware_test(emg_files, imu_files, output):
    metrics = []
    for stream, files, compare in (
        ("emg", emg_files, emg_comparison),
        ("imu", imu_files, imu_comparison),
    ):
        for path in files:
            data = read_hardware_test(path, stream)
            if not data:
                raise ValueError(f"{path}: no {stream} samples")
            ts = np.asarray([int(row["synced_host_monotonic_ns"]) for row in data], dtype=np.int64)
            if stream == "emg":
                intervals = np.diff(ts)
                positive = intervals[intervals > 0]
                if not positive.size:
                    raise ValueError(f"{path}: EMG sample interval unavailable")
                options = {"sampling_rate_hz": 1e9 / float(np.median(positive))}
            else:
                if {row["sensor"] for row in data} != {"0", "1"}:
                    raise ValueError(f"{path}: both IMUs are needed")
                options = {"sensor_labels": {0: "Hardware Test IMU 1", 1: "Hardware Test IMU 2"}}
            result = compare(
                data,
                int(ts.min()),
                path.stem,
                output,
                xlabel="Time from first device timestamp [s]",
                **options,
            )
            for record in result:
                record["source_format"] = "hardware_test_device_clock"
            metrics.extend(result)
    return metrics


def run_filters(args):
    if args.hardware_test_emg or args.hardware_test_imu:
        if (
            not args.hardware_test_emg
            or not args.hardware_test_imu
            or args.ble_capture
            or args.interactive
        ):
            raise ValueError("Supply both Hardware Test options as a separate comparison")
        if len(set(args.hardware_test_emg)) != 3 or len(set(args.hardware_test_imu)) != 3:
            raise ValueError("Choose three different Hardware Test recordings per stream")
        args.output.mkdir(parents=True, exist_ok=True)
        try:
            metrics = compare_hardware_test(
                args.hardware_test_emg, args.hardware_test_imu, args.output
            )
        except (OSError, ValueError) as exc:
            raise ValueError(str(exc)) from exc
        write_csv(args.output / "filter_metrics.csv", metrics)
        print(f"Saved six Hardware Test figures and metrics to {args.output}")
        return
    if args.ble_capture:
        args.output.mkdir(parents=True, exist_ok=True)
        try:
            metrics = compare_capture_windows(args.ble_capture, args.output)
        except (OSError, ValueError) as exc:
            raise ValueError(str(exc)) from exc
        write_csv(args.output / "filter_metrics.csv", metrics)
        print(f"Saved six figures and metrics from one continuous BLE recording to {args.output}")
        return
    if args.interactive:
        args.subject = input(f"Subject [{args.subject}]: ").strip() or args.subject
        args.emg = input(f"Three EMG trials [{' '.join(args.emg)}]: ").upper().split() or args.emg
        args.imu = input(f"Three IMU trials [{' '.join(args.imu)}]: ").upper().split() or args.imu
    if (
        len(args.emg) != 3
        or len(args.imu) != 3
        or len(set(args.emg)) != 3
        or len(set(args.imu)) != 3
    ):
        raise ValueError("Choose three different trial IDs for each stream")
    try:
        emg_trials = select_trials(args.recordings, args.subject, args.emg, "emg")
        imu_trials = select_trials(args.recordings, args.subject, args.imu, "imu")
    except ValueError as exc:
        raise ValueError(str(exc)) from exc
    args.output.mkdir(parents=True, exist_ok=True)
    metrics = []
    for stream, trials, compare in (
        ("emg", emg_trials, emg_comparison),
        ("imu", imu_trials, imu_comparison),
    ):
        for trial in trials:
            rows = load_csv(trial / "ble" / f"{stream}.csv")
            if not rows:
                raise ValueError(f"{trial}: {stream}.csv is empty")
            label = f"{trial.parent.name}_{trial.name.split('_')[0]}"
            print(f"Comparing {stream.upper()} in {label}")
            metrics.extend(compare(rows, get_trial_start(trial), label, args.output))
    write_csv(args.output / "filter_metrics.csv", metrics)
    print(f"Saved six figures and metrics to {args.output}")


def run_geometry(args):
    output = args.output
    if output is None and args.save:
        output = args.pose.with_name("camera_geometry_diagnostics.png")
    diagnose_pose(args.pose, side=args.side, threshold_cm=args.threshold_cm, output=output)


def run_geometry_batch(args):
    subject_root = args.recordings / args.subject
    poses = sorted(subject_root.glob("T*/camera/pose.json"))
    if not poses:
        raise ValueError(f"No camera pose files under {subject_root}")
    successes = 0
    for pose in poses:
        trial = pose.parent.parent.name
        try:
            diagnose_pose(
                pose,
                side=args.side,
                threshold_cm=args.threshold_cm,
                output=args.output / f"{args.subject}_{trial}_geometry.png",
            )
        except ValueError as exc:
            print(f"Skipped geometry for {trial}: {exc}")
        else:
            successes += 1
    if not successes:
        raise ValueError("No camera file had enough metric landmarks for geometry diagnostics")


def run_validation(runner, args, *, needs_numpy=True, needs_plot=True):
    if needs_numpy and np is None:
        raise ValueError("Install NumPy to run this validation (python -m pip install numpy)")
    if needs_plot and plt is None:
        raise ValueError("Install Matplotlib to render figures (python -m pip install matplotlib)")
    return runner(args) or 0


def run_all(args):
    jobs = (
        ("overview", run_overview, "", False, False),
        ("emg", run_emg, "emg", True, True),
        ("imu", run_imu, "imu", True, True),
        ("shoulder", run_shoulder, "shoulder", True, True),
        ("geometry", run_geometry_batch, "geometry", True, True),
        ("filters", run_filters, "filter_comparison", True, True),
    )
    report = {}
    for name, runner, folder, needs_numpy, needs_plot in jobs:
        print(f"\n=== {name} ===")
        output = args.output / folder
        options = argparse.Namespace(**{**vars(args), "output": output, "plot": True})
        try:
            status = run_validation(runner, options, needs_numpy=needs_numpy, needs_plot=needs_plot)
        except (OSError, ValueError, KeyError) as exc:
            report[name] = {"status": "incomplete", "output": str(output), "reason": str(exc)}
            print(f"Incomplete: {exc}")
        else:
            report[name] = {"status": "ok" if status == 0 else "incomplete", "output": str(output)}
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / "validation_run.json"
    path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"\nValidation report: {path}")
    return int(any(job["status"] != "ok" for job in report.values()))


def add_dataset_options(parser, *, folder="", subject=None, processed=False):
    parser.add_argument("--recordings", type=Path, default=RECORDINGS_DIR)
    parser.add_argument("--output", type=Path, default=VALIDATION_DIR / folder)
    parser.add_argument("--subject", default=subject)
    if processed:
        parser.add_argument("--processed", type=Path, default=PROCESSED_DIR)


def add_shoulder_options(parser):
    defaults = VisionConfig()
    parser.add_argument("--trials", nargs="+", default=SHOULDER_TRIALS, metavar="TRIAL")
    parser.add_argument("--window", type=float, default=defaults.shoulder_reference_window_s)
    parser.add_argument("--limit", type=float, default=defaults.shoulder_max_displacement_m)
    parser.add_argument(
        "--boundary-tolerance",
        type=float,
        default=defaults.shoulder_boundary_tolerance_m,
        help="Input tolerance near the boundary in metres (0 for strict rejection)",
    )


def add_filter_options(parser):
    parser.add_argument("--emg", nargs=3, default=["T007", "T023", "T026"], metavar="TRIAL")
    parser.add_argument("--imu", nargs=3, default=["T001", "T013", "T016"], metavar="TRIAL")
    parser.add_argument(
        "--ble-capture", type=Path, help="Compare three windows from one continuous BLE capture"
    )
    parser.add_argument("--hardware-test-emg", type=Path, nargs=3, metavar="CSV")
    parser.add_argument("--hardware-test-imu", type=Path, nargs=3, metavar="CSV")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)

    all_checks = commands.add_parser("all", help="Run all six validation reports")
    add_dataset_options(all_checks, subject="S100", processed=True)
    add_shoulder_options(all_checks)
    add_filter_options(all_checks)
    all_checks.add_argument("--side", choices=("left", "right"))
    all_checks.add_argument("--threshold-cm", type=float, default=5.0)
    all_checks.set_defaults(runner=run_all, interactive=False)

    overview = commands.add_parser(
        "overview", help="Summarize exported sensor quality by trial and group"
    )
    add_dataset_options(overview, processed=True)
    overview.set_defaults(runner=run_overview)

    for name, runner in (("emg", run_emg), ("imu", run_imu)):
        sensor = commands.add_parser(name, help=f"Compare raw and exported {name.upper()} data")
        add_dataset_options(sensor, folder=name, processed=True)
        sensor.add_argument("--plot", action="store_true", help="Save a figure per trial")
        sensor.set_defaults(runner=runner)

    shoulder = commands.add_parser(
        "shoulder", help="Compare raw, original, limited and fixed shoulder positions"
    )
    add_dataset_options(shoulder, folder="shoulder", subject="S100")
    add_shoulder_options(shoulder)
    shoulder.set_defaults(runner=run_shoulder)

    geometry = commands.add_parser("geometry", help="Inspect a single camera JSON or JSONL file")
    geometry.add_argument("pose", type=Path)
    geometry.add_argument("--side", choices=("left", "right"))
    geometry.add_argument(
        "--threshold-cm", type=float, default=5.0, help="Threshold for frame-to-frame jumps"
    )
    geometry.add_argument(
        "--save", action="store_true", help="Save camera_geometry_diagnostics.png beside the input"
    )
    geometry.add_argument("--output", type=Path, help="Save the plot to this PNG path")
    geometry.set_defaults(runner=run_geometry)

    filters = commands.add_parser(
        "filters", help="Reprocess raw EMG and IMU using different EMA parameters"
    )
    add_dataset_options(filters, folder="filter_comparison", subject="S100")
    add_filter_options(filters)
    filters.add_argument("--interactive", action="store_true")
    filters.set_defaults(runner=run_filters)

    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv:
        argv = ["overview"]
    elif argv[0].startswith("--") and argv[0] != "--help":
        argv.insert(0, "overview")
    args = parser.parse_args(argv)
    try:
        if args.command == "all":
            return run_all(args)
        return run_validation(
            args.runner,
            args,
            needs_numpy=args.command != "overview",
            needs_plot=args.command in ("shoulder", "geometry", "filters")
            or getattr(args, "plot", False),
        )
    except (OSError, ValueError, KeyError) as exc:
        parser.exit(1, f"Validation incomplete: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
