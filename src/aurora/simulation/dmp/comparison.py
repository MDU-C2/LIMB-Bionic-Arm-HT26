# Christian och Majd
"""Plot and inspect original/DMP angles with explicit time scaling and error units."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

import numpy as np

from aurora.json_utils import read_json_object
from aurora.paths import REPOSITORY_ROOT

os.environ.setdefault("MPLCONFIGDIR", str(REPOSITORY_ROOT / "outputs/cache/matplotlib"))


def comparison_figure(directory, *, duration_scale=None):
    from matplotlib.figure import Figure

    directory = Path(directory)
    report = read_json_object(directory / "experiment.json")
    with np.load(directory / "comparison.npz", allow_pickle=False) as data:
        time = data["time_s"]
        if "trajectory_demo" in data and "trajectory_fit" in data:
            original, generated = data["trajectory_demo"], data["trajectory_fit"]
        else:
            original, generated = data["q_demo_rad"], data["q_fit_rad"]
    scale = report["duration_scale"] if duration_scale is None else duration_scale
    if not np.isfinite(scale) or not 0.25 <= scale <= 4:
        raise ValueError("Duration multiplier must be between 0.25 and 4")
    channels = report.get("channel_order", report.get("joint_order"))
    if not isinstance(channels, list) or len(channels) != original.shape[1]:
        raise ValueError("DMP channel metadata does not match the comparison trajectory")
    units = report.get("units", {})
    if isinstance(units, str):
        units = dict.fromkeys(channels, units)
    labels = {
        "elbow_flexion": "Elbow flexion",
        "shoulder_flexion": "Shoulder flexion",
        "shoulder_abduction": "Shoulder abduction",
        "shoulder_internal_rotation": "Shoulder internal rotation",
        "shoulder_rotation_proxy": "Shoulder rotation proxy (estimated)",
        "emg_activation": "Calibrated EMG activation",
        "grip_target": "Grip target",
    }
    figure = Figure(figsize=(12, 2.25 * len(channels)), constrained_layout=True)
    axes = figure.subplots(len(channels), 2, squeeze=False)
    marker = "SYNTHETIC — " if report.get("synthetic") else ""
    figure.suptitle(
        f"{marker}DMP comparison | duration ×{scale:g}\n"
        "Reconstruction of source estimates; error aligned by movement phase",
        fontsize=13,
    )
    for i, channel in enumerate(channels):
        label = labels.get(channel, channel.replace("_", " ").title())
        left, right = axes[i]
        if units.get(channel, "rad") == "rad":
            source_values = np.rad2deg(original[:, i])
            generated_values = np.rad2deg(generated[:, i])
            y_label, symbol = "Angle (degrees)", "°"
        else:
            source_values = 100.0 * original[:, i]
            generated_values = 100.0 * generated[:, i]
            y_label, symbol = "Normalized signal (%)", "%"
        left.plot(time, source_values, label="Original", color="#326da8", linewidth=1.8)
        left.plot(
            time * scale,
            generated_values,
            label="DMP",
            color="#df6d25",
            linestyle="--",
        )
        left.set(title=label, ylabel=y_label)
        error = generated_values - source_values
        rmse = np.sqrt(np.mean(error**2))
        right.plot(time / time[-1], error, color="#a83d56")
        right.axhline(0, color="gray", linewidth=0.6)
        right.set(
            title=f"RMSE {rmse:.2f}{symbol} | maximum {np.max(np.abs(error)):.2f}{symbol}",
            ylabel=f"DMP − original ({'degrees' if symbol == '°' else 'percentage points'})",
        )
        for axis in (left, right):
            axis.grid(alpha=0.2)
        left.legend(loc="best", fontsize=8)
    axes[-1, 0].set_xlabel("Time (seconds)")
    axes[-1, 1].set_xlabel("Movement phase (0–1)")
    return figure


def save_comparison(directory):
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    figure = comparison_figure(directory)
    FigureCanvasAgg(figure)
    figure.savefig(Path(directory) / "comparison.png", dpi=140)
    figure.clear()


def show_comparison(directory):
    import tkinter as tk
    from tkinter import ttk

    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

    directory = Path(directory).resolve()
    report = read_json_object(directory / "experiment.json")
    if report.get("status") != "complete":
        raise ValueError("Choose a completed DMP experiment folder")
    window = tk.Tk()
    window.title("AURORA | DMP comparison")
    window.geometry("1180x900")
    controls = ttk.Frame(window, padding=8)
    controls.pack(fill="x")
    ttk.Label(controls, text="Movement duration multiplier").pack(side="left")
    value = tk.StringVar(value=f"{report['duration_scale']:g}")
    choices = sorted({0.5, 1.0, 2.0, float(report["duration_scale"])})
    selector = ttk.Combobox(
        controls, textvariable=value, values=[f"{x:g}" for x in choices], state="readonly", width=7
    )
    selector.pack(side="left", padx=8)
    status = tk.StringVar()
    ttk.Label(controls, textvariable=status).pack(side="left")
    message = "SYNTHETIC EXERCISE. " if report.get("synthetic") else ""
    message += " ".join(report.get("warnings", []))
    ttk.Label(window, text=message, wraplength=1100, padding=8).pack(fill="x")
    ttk.Label(
        window,
        text="Simulator: Play DMP trajectory → choose this folder. "
        "Its duration multiplier is relative to the exported duration.\n" + str(directory),
        wraplength=1100,
        padding=8,
    ).pack(fill="x")
    plot = ttk.Frame(window)
    plot.pack(fill="both", expand=True)
    figure = comparison_figure(directory)
    canvas = FigureCanvasTkAgg(figure, master=plot)
    toolbar = NavigationToolbar2Tk(canvas, plot)
    canvas.get_tk_widget().pack(fill="both", expand=True)
    original_time = np.array(figure.axes[0].lines[0].get_xdata())

    def redraw(*_):
        scale = float(value.get())
        for axis in figure.axes[::2]:
            axis.lines[1].set_xdata(original_time * scale)
            axis.relim()
            axis.autoscale_view()
        marker = "SYNTHETIC — " if report.get("synthetic") else ""
        figure.suptitle(
            f"{marker}DMP comparison | duration ×{scale:g}\n"
            "Reconstruction of source estimates; error aligned by movement phase",
            fontsize=13,
        )
        toolbar.update()
        canvas.draw_idle()
        status.set(
            f"Original: {report['original_duration_s']:.2f}s  |  DMP: "
            f"{report['original_duration_s'] * scale:.2f}s (view only; saved experiment unchanged)"
        )

    selector.bind("<<ComboboxSelected>>", redraw)
    redraw()
    window.mainloop()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--path", type=Path, required=True)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args(argv)
    try:
        if args.headless:
            save_comparison(args.path)
        else:
            show_comparison(args.path)
        return 0
    except (OSError, ValueError, KeyError) as error:
        print(f"Cannot open DMP comparison: {error}", flush=True)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
