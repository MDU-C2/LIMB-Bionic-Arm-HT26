# Jonas Gerne
"""AURORA EMG-only validation; read-only input, outputs to outputs/validation/emg/.

Usage (from Preprocessing/):
    python validate_emg.py --subject S100
    python validate_emg.py --subject S100 --plot

Inspects processed EMG and (when present) raw BLE ADC recordings for trials
4-12, 13-18 and 23-31. Focus: arm motion 10-12; contractions 7-9, 23-28.
This reports descriptive diagnostics, not definitive motion artifact classification
or physiological onset latency.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
GROUPS = {
    "mounted_rest": range(4, 7),
    "hand_squeeze": range(7, 10),
    "four_step_arm": range(10, 13),
    "forearm_motion": range(13, 16),
    "sideways_motion": range(16, 19),
    "hand_open_close": range(23, 26),
    "cup_open_grip": range(26, 29),
    "arm_forward_down": range(29, 32),
}
GROUP_BY_N = {num: group for group, nums in GROUPS.items() for num in nums}


def load_csv(path: Path):
    if not path.is_file():
        return []
    with path.open(newline="", encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def numeric(rows, key):
    a = []
    for r in rows:
        try:
            a.append(float(r[key]))
        except (KeyError, ValueError, TypeError):
            a.append(float("nan"))
    return np.asarray(a)


def timestamps(rows, key):
    a = []
    for r in rows:
        try:
            a.append(int(r[key]))
        except (KeyError, ValueError, TypeError):
            a.append(-1)
    return np.asarray(a, dtype=np.int64)


def summarize(values):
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


def analyze(trial, output, plot=False):
    processed_path = (
        ROOT / "outputs" / "processed" / trial.parent.name / trial.name / "emg_processed.csv"
    )
    raw_path = trial / "ble" / "emg.csv"
    proc = load_csv(processed_path)
    raw = load_csv(raw_path)
    m = re.match(r"T(\d+)", trial.name, flags=re.I)
    num = int(m.group(1)) if m else -1
    result = {
        "subject": trial.parent.name,
        "trial": trial.name,
        "number": num,
        "group": GROUP_BY_N.get(num, "other"),
        "processed_n": len(proc),
        "raw_n": len(raw),
    }
    if not proc:
        result["note"] = "Missing processed EMG"
        return result
    pt = timestamps(proc, "timestamp_ns")
    activity = numeric(proc, "activity")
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
        med, sd, p95 = summarize(arr)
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
        rt = timestamps(raw, "synced_host_monotonic_ns")
        raw_x = numeric(raw, "value")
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--subject", default=None)
    parser.add_argument("--plot", action="store_true", help="Save three-panel graph for each trial")
    args = parser.parse_args()
    recordings = ROOT / "outputs" / "recordings"
    output = ROOT / "outputs" / "validation" / "emg"
    output.mkdir(parents=True, exist_ok=True)
    trials = sorted({p.parent.parent for p in recordings.rglob("ble/emg.csv")})
    trials = [
        t
        for t in trials
        if re.match(r"T(\d+)", t.name, re.I)
        and int(re.match(r"T(\d+)", t.name, re.I).group(1)) in GROUP_BY_N
        and (args.subject is None or t.parent.name == args.subject)
    ]
    if not trials:
        raise SystemExit("No matching trials under outputs/recordings")
    results = [analyze(t, output, plot=args.plot) for t in trials]
    path = output / "emg_diagnostics.csv"
    columns = list(dict.fromkeys(k for r in results for k in r))
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=columns)
        writer.writeheader()
        writer.writerows(results)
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


if __name__ == "__main__":
    main()
