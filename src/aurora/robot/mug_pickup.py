# Majd
"""Detect a mug at a marked pickup point and run the transfer demo."""

import argparse
from contextlib import ExitStack, suppress
from math import hypot
import os
from pathlib import Path
import subprocess
import sys
from threading import Event
from time import monotonic

from aurora.paths import PACKAGE_DIRECTORY
from aurora.recording.common import STOP_COMMAND, enable_ctrl_break_as_interrupt
from aurora.robot.mug_transfer import MugTransfer, load_plan
from aurora.robot.orin_connection import RemoteBench
from aurora.robot.ssh_password import read_password
from aurora.robot.taught_limits import load_profile
from aurora.sensors.camera.cup_detection import CupDetector
from aurora.sensors.camera.oak_camera import PreviewFrames, build_pipeline, configure_depthai_runtime


WINDOW = "AURORA | Camera mug pickup"
FRAME_AGE = 0.75
STABLE_FRAMES = 4


class PickupGate:
    def __init__(self, center=None, radius=0.07):
        self.center, self.radius = center, radius
        self.count, self.last_frame = 0, -float("inf")
        self.status = "Click the image to mark the pickup point." if center is None else "Waiting for camera."

    def mark(self, x, y):
        self.center = x, y
        self.count = 0

    def observe(self, detections, width, height, stamp, now):
        if stamp <= self.last_frame:
            return
        if stamp - self.last_frame >= FRAME_AGE or now - stamp >= FRAME_AGE:
            self.count = 0
        self.last_frame = stamp
        if self.center is None:
            self.status = "Click the image to mark the pickup point."
        elif len(detections) != 1:
            self.status = "No mug detected." if not detections else "Leave just one mug in view."
        else:
            x1, y1, x2, y2 = detections[0]["bbox_xyxy"]
            dx = (x1 + x2) / 2 - self.center[0] * width
            dy = (y1 + y2) / 2 - self.center[1] * height
            if hypot(dx, dy) <= self.radius * min(width, height) and now - stamp < FRAME_AGE:
                self.count = min(STABLE_FRAMES, self.count + 1)
                self.status = f"Mug at pickup point ({self.count}/{STABLE_FRAMES})"
                return
            self.status = "Move the mug into the pickup circle."
        self.count = 0

    def ready(self, now):
        return self.count == STABLE_FRAMES and now - self.last_frame < FRAME_AGE


def frame_reader(args, cv2, stack):
    if args.camera == "oak" and args.video is None:
        configure_depthai_runtime()
        import depthai as dai

        pipeline, rgb, _ = build_pipeline(dai)
        pipeline.start()
        stack.callback(pipeline.stop)
        frames = PreviewFrames()

        def read():
            frame, _ = frames.poll(rgb, None)
            return (frame.latest_frame, frame.received_at_s) if frame else (None, None)

        return read

    capture = cv2.VideoCapture(str(args.video) if args.video else args.device_index)
    stack.callback(capture.release)
    if not capture.isOpened():
        raise OSError("Could not open the video or webcam. Check the source and close other camera apps.")

    def read():
        ok, image = capture.read()
        if not ok and args.video:
            raise EOFError
        return (image, monotonic()) if ok else (None, None)

    return read


def table_targets(corners, bbox, destination):
    """Estimate the cup footprint and drop mark in normalized tabletop coordinates."""
    import cv2
    import numpy as np

    source = np.asarray(corners, np.float32)
    if (source.shape != (4, 2) or not cv2.isContourConvex(source)
            or cv2.contourArea(source, oriented=True) < 1500):
        raise ValueError("Invalid corners. Press C and click clockwise from the top left.")
    mapping = cv2.getPerspectiveTransform(source, np.float32([[0, 1], [1, 1], [1, 0], [0, 0]]))
    x1, _, x2, y2 = bbox
    points = np.float32([[[(x1 + x2) / 2, y2], destination]])
    uv = cv2.perspectiveTransform(points, mapping).reshape(-1)
    if not np.isfinite(uv).all() or np.any(uv <= 0) or np.any(uv >= 1):
        raise ValueError("Cup or destination outside the marked tabletop. Press C to retry.")
    return uv.tolist()


def draw_preview(cv2, image, detections, gate, controls, message, marks=()):
    frame = image.copy()
    height, width = frame.shape[:2]
    ready = gate.ready(monotonic())
    colour = (80, 225, 85) if ready else (25, 195, 255)
    if gate.center is not None:
        x, y = gate.center
        cv2.circle(frame, (round(x * width), round(y * height)),
                   round(gate.radius * min(width, height)), colour, 2)
    for detection in detections:
        x1, y1, x2, y2 = map(int, detection["bbox_xyxy"])
        cv2.rectangle(frame, (x1, y1), (x2, y2), (80, 225, 85), 2)
        cv2.putText(frame, f'Mug {detection["confidence"]:.0%}', (x1, max(19, y1 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (80, 225, 85), 2)
    cv2.rectangle(frame, (0, 0), (width, 78), (26, 22, 18), -1)
    status = gate.status if monotonic() - gate.last_frame < FRAME_AGE else "Waiting for fresh camera frames."
    for row, (line, ink) in enumerate(((status, colour), (controls, (240, 240, 240)),
                                       (message, (240, 240, 240))), start=1):
        cv2.putText(frame, line, (9, row * 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, ink, 1, cv2.LINE_AA)
    for i, point in enumerate(marks):
        cv2.circle(frame, point, 5, (245, 180, 50), -1)
        if 0 < i < 4:
            cv2.line(frame, marks[i - 1], point, (245, 180, 50), 2)
        if i == 3:
            cv2.line(frame, point, marks[0], (245, 180, 50), 2)
    cv2.imshow(WINDOW, frame)


def run(args, password, closing):
    import cv2
    import numpy as np

    center, radius, waypoints = load_plan(args.plan) if args.plan else (None, 0.07, None)
    taught = load_profile(args.host, args.channel) if args.live else None
    gate = PickupGate(center, radius)
    message = "Connecting to Orin..." if args.live else "Simulator preview"
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    detections = []
    simulation = None
    transfer = None
    marks = []
    prompts = ("top left", "top right", "bottom right", "bottom left", "drop circle 3")
    mapping = False

    def report(line):
        nonlocal message
        message = line
        print(line, flush=True)

    def mark(event, x, y, _flags, _param):
        height, width = image.shape[:2]
        if event == cv2.EVENT_LBUTTONDOWN and 0 <= x < width and 0 <= y < height:
            if mapping and len(marks) < 5:
                marks.append((x, y))
                report("Click " + prompts[len(marks)] if len(marks) < 5 else "Click the mug centre, then press S.")
            else:
                gate.mark(x / width, y / height)

    def stop_simulation():
        if simulation is not None and simulation.poll() is None:
            with suppress(OSError):
                simulation.stdin.write(STOP_COMMAND)
                simulation.stdin.close()
            try:
                simulation.wait(timeout=3)
            except subprocess.TimeoutExpired:
                simulation.kill()
                simulation.wait()

    with ExitStack() as stack:
        detector = CupDetector(cv2, np, threshold=0.35)
        stack.callback(detector.close)
        if detector.status != "ready":
            raise ValueError("The bundled cup detection model is missing.")
        read = frame_reader(args, cv2, stack)
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        stack.callback(cv2.destroyAllWindows)
        stack.callback(stop_simulation)
        if args.live:
            axes = set().union(*(targets.keys() for targets in waypoints.values()))
            remote = RemoteBench(args.host, args.channel, sorted(axes), password=password)
            stack.callback(remote.shutdown)
            transfer = MugTransfer(remote, waypoints, taught, report)
        else:
            cv2.setMouseCallback(WINDOW, mark)

        video_interval = 1 / 20 if args.video else 0
        next_frame = 0.0
        video_finished = False
        while not closing.is_set():
            now = monotonic()
            if now >= next_frame and not video_finished:
                next_frame = now + video_interval
                try:
                    frame, stamp = read()
                except EOFError:
                    video_finished = True
                    report("Video ended. Reopen to replay.")
                    frame = None
                if frame is not None:
                    # Use a fixed display width for camera and file sources.
                    width = 720
                    height = round(frame.shape[0] * width / frame.shape[1])
                    if frame.shape[1] != width:
                        frame = cv2.resize(frame, (width, height))
                    image = frame
                    detections = detector.detect(image)
                    gate.observe(detections, width, height, stamp, monotonic())

            if transfer is not None:
                if transfer.stages is not None and monotonic() - gate.last_frame >= FRAME_AGE:
                    raise ValueError("Camera frames stopped during the transfer.")
                transfer.tick()
                controls = "E: Confirm reference and enable | R: Start | X: Stop | Esc: Close"
            else:
                controls = "Click mug | C: Map table | S: Run V11 | Esc: Close"
                if simulation is not None and simulation.poll() is not None:
                    report("Simulator closed." if simulation.returncode == 0 else
                           "Simulator failed. See Activity for details.")
                    simulation.stdin.close()
                    simulation = None
            draw_preview(cv2, image, detections, gate, controls, message, marks)
            key = cv2.waitKey(15) & 0xFF
            if key in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                return
            if transfer is not None and key == ord("x"):
                transfer.stop("Stop requested. Verify at the arm.")
            if transfer is not None and key == ord("e"):
                try:
                    transfer.enable()
                except ValueError as error:
                    report(str(error))
            if key == ord("r") and transfer is not None:
                if not gate.ready(monotonic()):
                    report("Wait for a stable mug detection at the pickup mark.")
                elif transfer.state != "enabled" or transfer.stages is not None:
                    report("Enable idle motion before starting the pickup.")
                else:
                    try:
                        transfer.start()
                    except ValueError as error:
                        if transfer.stages is not None:
                            raise
                        report(str(error))
            if key == ord("c") and transfer is None and simulation is None:
                marks.clear()
                mapping = True
                gate = PickupGate()
                report("Click tabletop corners clockwise. Start at top left.")
            if key == ord("s") and transfer is None and simulation is None:
                if gate.ready(monotonic()):
                    options = []
                    for dim in ("width", "depth", "height", "gap"):
                        options.extend(["--" + dim, str(getattr(args, dim))])
                    if mapping:
                        if len(marks) != 5:
                            report("Finish marking the table first.")
                            continue
                        try:
                            targets = table_targets(marks[:4], detections[0]["bbox_xyxy"], marks[4])
                        except ValueError as exc:
                            report(str(exc))
                            continue
                        options.extend(["--markers", *map(str, targets)])
                    environment = dict(os.environ)
                    paths = [str(PACKAGE_DIRECTORY.parent), environment.get("PYTHONPATH")]
                    environment["PYTHONPATH"] = os.pathsep.join(path for path in paths if path)
                    environment["AURORA_GUI_CONTROL"] = "1"
                    simulation = subprocess.Popen(
                        [args.simulation_python, "-u", "-m", "aurora.simulation.dmp.v11", "--live", "--once", *options],
                        stdin=subprocess.PIPE,
                        text=True,
                        env=environment,
                    )
                    report("Started the simulator cup transfer.")
                else:
                    report("Wait for a stable mug detection at the pickup mark.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", choices=("oak", "webcam"), default="oak")
    parser.add_argument("--device-index", type=int, default=0)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--width", type=float, default=66)
    parser.add_argument("--depth", type=float, default=56)
    parser.add_argument("--height", type=float, default=42.5)
    parser.add_argument("--gap", type=float, default=28)
    parser.add_argument("--simulation-python", default=sys.executable)
    parser.add_argument("--plan", type=Path)
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--host", default="")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.live and (not args.host or not args.plan or args.video):
        parser.error("Live mode needs an Orin host, a calibrated plan, and a live camera.")
    if args.password_stdin and not args.live:
        parser.error("SSH credentials are only used in live mode.")
    password = read_password() if args.password_stdin else None
    closing = Event()
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=closing.set)
    try:
        run(args, password, closing)
    except (ImportError, OSError, ValueError, RuntimeError) as error:
        print(f"Mug pickup: {error}", file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
