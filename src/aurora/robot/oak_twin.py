# Majd, Christian
"""Record paired OAK-D frames and replay them from the local camera session."""

import argparse
import json
from contextlib import ExitStack
from pathlib import Path
from threading import Event
from time import monotonic

import cv2
import numpy as np

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.recording.oak_session import CameraSession
from aurora.sensors.camera.oak_camera import DEPTH_MATCH_TOLERANCE_NS, FRAME_SIZE, TWIN_MODES


def calibration_matrix(values):
    matrix = np.asarray(values, dtype=float)
    if (matrix.shape != (3, 3) or not np.isfinite(matrix).all()
            or matrix[0, 0] <= 0 or matrix[1, 1] <= 0):
        raise ValueError("Missing or invalid OAK-D camera calibration.")
    return matrix


def save_pair(session, frame, depth):
    if (depth is None or depth.device_time_ns is None or frame.device_time_ns is None
            or abs(frame.device_time_ns - depth.device_time_ns) > DEPTH_MATCH_TOLERANCE_NS
            or min(frame.frame_time_ns, depth.frame_time_ns) < session.started_host_monotonic_ns):
        return
    session.add_depth(depth)
    session.add_frame(frame.latest_frame, None, {}, host_monotonic_ns=frame.frame_time_ns,
                      frame_sequence=frame.frame_sequence, device_frame_sequence=frame.device_frame_sequence,
                      device_time_ns=frame.device_time_ns, save_observation=False)


def record(output, closing, mode="balanced"):
    import tkinter as tk
    from tkinter import ttk

    from aurora.sensors.camera.oak_camera import open_camera

    with ExitStack() as stack:
        frames, rgb, depth_queue, intrinsics = open_camera(stack, stereo=True, mode=mode)
        session = CameraSession(
            cv2, "robot", "left", depth_enabled=True, directory=output, raw_video=True,
            metadata={"robot_twin": True, "depth_mode": mode, "camera_intrinsics": calibration_matrix(intrinsics).tolist(),
                      "complete": False},
        )
        root = tk.Tk()
        stack.callback(root.destroy)
        root.title("AURORA | Record OAK-D RGB + depth")
        root.protocol("WM_DELETE_WINDOW", closing.set)
        preview = ttk.Label(root)
        preview.pack()
        status = tk.StringVar(value="Waiting for synchronized RGB and depth...")
        ttk.Label(root, textvariable=status, padding=8).pack()
        requested = Event()
        button = ttk.Button(root, text="Start recording", command=requested.set, state="disabled")
        button.pack(pady=8)
        last_pair = monotonic()
        try:
            while not closing.is_set():
                root.update()
                if closing.is_set():
                    break
                if requested.is_set() and not session.recording:
                    session.start()
                    button.configure(text="Stop and save", command=closing.set)
                frame, depth = frames.poll(rgb, depth_queue)
                if monotonic() - last_pair > 8:
                    raise RuntimeError("No matching RGB and depth for eight seconds. Check the OAK-D connection.")
                if frame is None or depth is None:
                    closing.wait(.003)
                    continue
                last_pair = monotonic()
                if session.recording:
                    save_pair(session, frame, depth)
                    status.set(f"Recording    {monotonic() - session.started:.1f} s    {session.depth_frames} pairs")
                else:
                    status.set("RGB and depth ready. Start with the arm lowered and visible.")
                    button.configure(state="normal")
                colors = cv2.applyColorMap(cv2.convertScaleAbs(depth.depth_mm, alpha=.10), cv2.COLORMAP_TURBO)
                colors[depth.depth_mm == 0] = 0
                image = np.hstack([cv2.resize(view, (416, 312)) for view in (frame.latest_frame, colors)])
                photo = tk.PhotoImage(data=cv2.imencode(".ppm", image)[1].tobytes(), format="PPM")
                preview.configure(image=photo)
                preview.image = photo
            session.metadata["complete"] = session.depth_frames > 0
        finally:
            if session.recording:
                session.stop()
        if session.session is not None:
            if not session.depth_frames:
                raise ValueError("Recording ended before the first synchronized frame.")
            print(f"Saved {session.depth_frames} RGB + depth pairs. Open {output / 'video.mp4'} in Camera arm twin.")


class StereoReplay:
    """Map each encoded video frame, including duplicated frames, to its paired depth map."""

    @classmethod
    def open(cls, video):
        folder = video.parent
        meta = folder / "meta.json"
        if video.name.lower() != "video.mp4" or not meta.is_file():
            return None
        metadata = json.loads(meta.read_text(encoding="utf-8"))
        if not metadata.get("robot_twin"):
            return None
        if not metadata.get("complete"):
            raise ValueError("This OAK-D session was interrupted. Choose a completed recording.")
        return cls(folder, metadata)

    def __init__(self, folder, metadata):
        self.mode = metadata.get("depth_mode", "performance")
        if self.mode not in TWIN_MODES:
            raise ValueError("Unsupported recorded OAK-D depth mode.")
        self.folder = folder
        self.intrinsics = calibration_matrix(metadata["camera_intrinsics"])
        self.frames = []
        self.timestamps = []
        with (folder / "frame_times.jsonl").open(encoding="utf-8") as rgb, (
            folder / "depth_times.jsonl"
        ).open(encoding="utf-8") as depth:
            for index, (color_line, depth_line) in enumerate(zip(rgb, depth, strict=True)):
                color, distance = json.loads(color_line), json.loads(depth_line)
                skew = abs(color["device_time_ns"] - distance["device_time_ns"])
                copies = color["encoded_copies"]
                if (skew > DEPTH_MATCH_TOLERANCE_NS or distance["units"] != "mm"
                        or distance["file"] != f"depth/{index:06d}.png"
                        or color["video_frame_index"] != len(self.frames) or not 1 <= copies <= 25):
                    raise ValueError(f"Invalid OAK-D pair at frame {index}.")
                self.timestamps.append(color["device_time_ns"] / 1e9)
                self.frames.extend([index] * copies)
        if not self.frames or len(self.frames) != metadata["video_frame_count"]:
            raise ValueError("OAK-D session is missing frame timestamps.")

    def read(self, index, image):
        if index >= len(self.frames) or image.shape[1::-1] != FRAME_SIZE:
            raise ValueError("Video size or length does not match the OAK-D recording.")
        path = self.folder / "depth" / f"{self.frames[index]:06d}.png"
        depth = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_UNCHANGED)
        if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
            raise ValueError(f"Invalid depth map {path.name}.")
        return depth


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--depth-mode", choices=TWIN_MODES, default="balanced")
    args = parser.parse_args()
    closing = Event()
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=closing.set)
    try:
        record(args.output, closing, args.depth_mode)
    except (OSError, RuntimeError, ValueError, cv2.error, ImportError) as error:
        print(f"OAK-D recording failed: {error}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
