"""Render a 3D arm replay CSV as a real-time GIF."""

import argparse
import csv
from pathlib import Path

import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from .calibration import JOINTS, MAX_CAMERA_GAP_S


FPS = 25
LAYERS = (
    ("camera", "Camera", "tab:blue"),
    ("imu", "IMU arm, anchored at camera shoulder", "tab:orange"),
    ("fused", "Fusion", "tab:green"),
)


def render(csv_path, output, duration):
    with csv_path.open(encoding="utf-8-sig", newline="") as file:
        rows = list(csv.DictReader(file))
    times = np.array([float(row["time_s"]) for row in rows])
    if not len(times):
        raise ValueError("The replay CSV has no samples")
    layers = [layer for layer in LAYERS if f"{layer[0]}_wrist_x_m" in rows[0]]
    poses = {
        source: np.array([[[float(row[f"{source}_{joint}_{axis}_m"] or "nan")
                            for axis in "xyz"] for joint in JOINTS] for row in rows])
        for source, _, _ in layers
    }
    if "update" in rows[0]:
        # Camera samples are sparse in the event CSV. Show the last observed
        # pose for the same display window used by the event replay.
        camera = poses["camera"]
        last_camera = None
        for i, time in enumerate(times):
            if np.isfinite(camera[i]).all():
                last_camera = i
            elif last_camera is not None and time - times[last_camera] <= MAX_CAMERA_GAP_S:
                camera[i] = camera[last_camera]

    figure = Figure(figsize=(8, 6), dpi=100, layout="constrained")
    FigureCanvasAgg(figure)
    ax = figure.add_subplot(projection="3d")
    coordinates = np.concatenate(list(poses.values())).reshape(-1, 3)
    center = (np.nanmax(coordinates, axis=0) + np.nanmin(coordinates, axis=0)) / 2
    radius = max(np.nanmax(np.ptp(coordinates[np.isfinite(coordinates).all(axis=1)], axis=0)) / 2, 0.05)
    ax.set(xlim=(center[0] - radius, center[0] + radius),
           ylim=(center[1] - radius, center[1] + radius),
           zlim=(center[2] - radius, center[2] + radius),
           xlabel="X: lateral (m)", ylabel="Y: height (m)", zlabel="Z: signed depth (m)")
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=18, azim=-70, vertical_axis="y")
    artists = {}
    for source, label, color in layers:
        arm, = ax.plot([], [], [], "o-", color=color, linewidth=2.2, label=label)
        trail, = ax.plot([], [], [], color=color, alpha=0.45, linewidth=1.5)
        wrist, = ax.plot([], [], [], "o", color=color, markersize=8)
        artists[source] = (arm, trail, wrist)
    ax.legend(loc="upper left")
    title = ax.set_title("")
    trial = csv_path.stem.removesuffix("_3d")

    def update(frame):
        elapsed = frame / FPS
        stop = np.searchsorted(times, elapsed, side="right")
        for source, (arm, trail, wrist) in artists.items():
            path = poses[source]
            arm.set_data_3d(*(path[stop - 1].T if stop else ([], [], [])))
            trail.set_data_3d(*path[:stop, 2].T)
            wrist.set_data_3d(*path[stop - 1:stop, 2].T)
        title.set_text(f"{trial}  |  {elapsed:.2f} / {duration:g} s")

    frames = round(duration * FPS)
    animation = FuncAnimation(figure, update, frames=frames, interval=1000 / FPS)
    output.parent.mkdir(parents=True, exist_ok=True)
    animation.save(output, writer=PillowWriter(fps=FPS))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--duration", type=float, default=8)
    args = parser.parse_args()
    if not np.isfinite(args.duration) or args.duration < 1 / FPS:
        parser.error("duration must be at least one frame (0.04 s)")
    render(args.csv_path, args.output, args.duration)


if __name__ == "__main__":
    main()
