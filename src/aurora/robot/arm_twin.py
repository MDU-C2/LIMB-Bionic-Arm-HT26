# Majd
"""Show camera-measured motion beside simulator commands and run taught robot moves."""

import argparse
from contextlib import ExitStack
import csv
import json
from math import isfinite, pi
from pathlib import Path
from threading import Event
from time import monotonic
import tkinter as tk
from tkinter import ttk

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.can_protocol import MOTOR_AXES
from aurora.robot.mug_pickup import PickupGate
from aurora.robot.mug_transfer import MugTransfer, load_plan
from aurora.robot.orin_connection import RemoteBench
from aurora.robot.ssh_password import read_password
from aurora.robot.taught_limits import load_profile
from aurora.sensors.camera.cup_detection import CupDetector, add_cup_tracking
from aurora.sensors.camera.front_arm_pose import FrontArmPose, depth_landmarks
from aurora.sensors.camera.hand_tracking import ArmHandTracker
from aurora.sensors.camera.oak_camera import FRAME_SIZE, PreviewFrames, build_pipeline, configure_depthai_runtime, require_pose_model
from aurora.sensors.camera.oak_tracking import analyze_frame
from aurora.sensors.camera.rgb_arm_pose import MEASURED_AXES, POSE_AGE, robot_geometry
from aurora.sensors.fusion import interactive_control_targets
from aurora.simulation.interactive.settings import LEFT_ARM_LIMITS_DEG, LOWERED_POSE_DEG


ARM_AXES = ("shoulder_z", "shoulder_y", "shoulder_x", "elbow_x", "wrist_rotation")
SIM_TO_MOTOR = dict(zip(ARM_AXES, ("leftright", "updown", "upper", "elbow", "wrist"), strict=True))
MOTOR_TO_SIM = {motor: axis for axis, motor in SIM_TO_MOTOR.items()}
CAMERA_WINDOW = "AURORA | RGB arm tracking"


def load_mapping(path):
    mapping = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(mapping, dict) or set(mapping) != set(MOTOR_TO_SIM):
        raise ValueError("Axis map needs leftright, updown, upper, elbow and wrist.")
    for motor, settings in mapping.items():
        limit = LEFT_ARM_LIMITS_DEG[MOTOR_TO_SIM[motor]]
        if (not isinstance(settings, dict) or set(settings) != {"sim_zero", "sim_per_robot"}
                or not all(type(value) in (float, int) and isfinite(value) for value in settings.values())
                or not limit.lower <= settings["sim_zero"] <= limit.upper
                or not 0.1 <= abs(settings["sim_per_robot"]) <= 4):
            raise ValueError(f"{motor}: provide a valid simulator zero and signed degrees-per-degree scale.")
    return mapping


def motor_target(mapping, motor, angle):
    row = mapping[motor]
    return (angle - row["sim_zero"]) / row["sim_per_robot"]


def simulator_target(mapping, motor, target):
    axis = MOTOR_TO_SIM[motor]
    row = mapping[motor]
    value = row["sim_zero"] + target * row["sim_per_robot"]
    limit = LEFT_ARM_LIMITS_DEG[axis]
    if not limit.lower <= value <= limit.upper:
        raise ValueError(f"{motor}: mapped simulator angle {value:.1f}° is outside "
                         f"{limit.lower:g}° to {limit.upper:g}°.")
    return value


def validate_waypoint_mapping(mapping, waypoints):
    for stage, targets in waypoints.items():
        for motor in targets.keys() & MOTOR_TO_SIM.keys():
            try:
                simulator_target(mapping, motor, targets[motor])
            except ValueError as error:
                raise ValueError(f"{stage}: {error}") from error


class TwinDisplay:
    """Render two copies of the existing URDF in a single PyBullet viewer."""

    def __init__(self, p):
        from aurora.simulation.interactive.arm_control import AuroraArm, build_joint_index_map
        from aurora.simulation.model.robot_model import SIM_DIR, load_left_arm

        self.p = p
        p.connect(p.GUI)
        try:
            arm_orientation = p.getQuaternionFromEuler((0, 0, pi))
            torso_orientation = p.getQuaternionFromEuler((0, 0, -pi / 2))
            torso_visual = p.createVisualShape(
                p.GEOM_MESH, fileName=str(SIM_DIR / "arm" / "limb1_torso.stl"),
                meshScale=(0.001, 0.001, 0.001), rgbaColor=(0.42, 0.46, 0.52, 1),
            )
            self.bodies = []
            for shoulder_x in (-0.30, 0.50):
                # LIMB1 attaches its left shoulder 143 mm across and 298 mm up.
                p.createMultiBody(
                    baseMass=0, baseVisualShapeIndex=torso_visual,
                    basePosition=(shoulder_x - 0.143, 0, 0.75 - 0.298),
                    baseOrientation=torso_orientation,
                )
                body = load_left_arm(p, (shoulder_x, 0, 0.75), arm_orientation)
                self.bodies.append((body, build_joint_index_map(body, p)))
            self.arm = AuroraArm()
            p.resetDebugVisualizerCamera(1.7, 0, -12, (-0.04, -0.02, 0.60))
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.addUserDebugText("SIMULATOR TARGET", (-0.52, 0, 1.02), (0.25, 0.65, 1))
            self.camera_label = -1
        except BaseException:
            p.disconnect()
            raise

    def draw(self, commanded, measured, fresh):
        from aurora.simulation.interactive.arm_control import set_pose, sync_to_pybullet

        for (body, joints), pose in zip(self.bodies, (commanded, measured), strict=True):
            if pose is not None:
                set_pose(self.arm, pose)
                sync_to_pybullet(self.arm, body, joints, self.p, use_motors=False)
        status = "CAMERA ESTIMATE" if fresh else (
            "CAMERA STALE - LAST POSE" if measured else "CAMERA - WAITING FOR CALIBRATION"
        )
        self.camera_label = self.p.addUserDebugText(
            status, (0.28, 0, 1.02), (0.3, 0.8, 0.3) if fresh else (1, 0.65, 0.2),
            replaceItemUniqueId=self.camera_label,
        )

    def close(self):
        if self.p.isConnected():
            self.p.disconnect()

def open_camera(stack, *, stereo):
    configure_depthai_runtime()
    import depthai as dai

    pipeline, rgb, depth = build_pipeline(dai, use_depth=stereo)
    pipeline.start()
    stack.callback(pipeline.stop)
    intrinsics = None
    if stereo:
        calibration = pipeline.getDefaultDevice().readCalibration()
        intrinsics = calibration.getCameraIntrinsics(dai.CameraBoardSocket.CAM_A, *FRAME_SIZE)
    return PreviewFrames(), rgb, depth, intrinsics


def run(args, password, closing):
    import cv2
    import numpy as np
    import pybullet as p

    mapping = load_mapping(args.axis_map) if args.axis_map else None
    reference = ({axis: mapping[SIM_TO_MOTOR[axis]]["sim_zero"] for axis in ARM_AXES}
                 if mapping else dict(LOWERED_POSE_DEG))
    taught = load_profile(args.host, args.channel) if args.live else {}
    center, radius, waypoints = load_plan(args.plan) if args.plan else (None, 0.07, None)
    observable_motors = {SIM_TO_MOTOR[axis] for axis in MEASURED_AXES}
    if args.live and not waypoints and not taught.keys() & observable_motors:
        raise ValueError("Teach shoulder up/down or elbow travel before opening RGB control.")
    if waypoints is not None:
        validate_waypoint_mapping(mapping, waypoints)
    robot_view = args.tracking_source == "robot"
    gate = PickupGate(center, radius) if waypoints else None
    tracker = FrontArmPose()
    last_positions = last_frame = None
    camera_pose = camera_stamp = None
    motion = None
    target_pose = reference.copy()
    last_logged = None
    started = monotonic()

    with ExitStack() as stack:
        root = tk.Tk()
        stack.callback(root.destroy)
        root.title("AURORA | Camera arm twin")
        root.protocol("WM_DELETE_WINDOW", closing.set)
        display = TwinDisplay(p)
        stack.callback(display.close)
        if not args.no_camera:
            if not robot_view:
                import mediapipe as mp

                require_pose_model(mp, 1)
                pose_model = stack.enter_context(mp.solutions.pose.Pose(
                    model_complexity=1, min_detection_confidence=0.5, min_tracking_confidence=0.5,
                ))
                hands = ArmHandTracker(mp, cv2)
                stack.callback(hands.close)
            frames, rgb, depth_queue, intrinsics = open_camera(stack, stereo=robot_view)
            cv2.namedWindow(CAMERA_WINDOW)
            stack.callback(cv2.destroyAllWindows)
        cup_detector = None if args.no_camera else CupDetector(cv2, np, threshold=0.35 if gate else 0.25)
        if cup_detector is not None:
            stack.callback(cup_detector.close)
            if cup_detector.status != "ready":
                raise ValueError("The bundled cup detection model is missing.")

        labels = {}
        sliders = {}
        slider_values = {}
        status = tk.StringVar(value="Simulation only")
        camera = tk.StringVar()
        tracking_status = tk.StringVar()
        body = ttk.Frame(root, padding=12)
        body.pack(fill="both", expand=True)
        for column, heading in enumerate(("Joint", "Simulator target (°)", "Camera angle (°)", "Error (°)")):
            ttk.Label(body, text=heading).grid(row=0, column=column, padx=7, sticky="w")
        for row, axis in enumerate(ARM_AXES, start=1):
            limit = LEFT_ARM_LIMITS_DEG[axis]
            motor = SIM_TO_MOTOR[axis]
            ttk.Label(body, text=MOTOR_AXES[motor][0]).grid(row=row, column=0, sticky="w")
            slider_values[axis] = tk.DoubleVar(value=reference[axis])
            scale = tk.Scale(body, orient="horizontal", length=240, resolution=0.1,
                             from_=limit.lower, to=limit.upper, variable=slider_values[axis],
                             state="disabled" if waypoints else "normal")
            scale.grid(row=row, column=1, padx=7, sticky="ew")
            sliders[axis] = scale
            measured, error = tk.StringVar(value="—"), tk.StringVar(value="—")
            ttk.Label(body, textvariable=measured, width=17).grid(row=row, column=2)
            ttk.Label(body, textvariable=error, width=12).grid(row=row, column=3)
            labels[axis] = measured, error

        def report(message):
            status.set(message)
            print(message, flush=True)

        def calibrate():
            try:
                now = monotonic()
                if last_frame is None or now - last_frame >= POSE_AGE:
                    raise ValueError("Wait for a fresh camera frame.")
                if motion is not None:
                    if motion.stages is not None or motion.state != "disabled":
                        raise ValueError("Disable motion before calibrating.")
                    motion.check_reference(now)
                tracker.calibrate(last_positions, reference)
                report("Reference captured.")
            except ValueError as error:
                report(str(error))

        def enable():
            try:
                if motion.state != "disabled":
                    raise ValueError("Motion is already enabled or busy.")
                if not tracker.fresh(monotonic()):
                    raise ValueError("Capture the reference and wait for fresh RGB and stereo depth.")
                if not cleared.get():
                    raise ValueError("Confirm the work area and power cutoff first.")
                cleared.set(False)
                motion.enable(check_plan=waypoints is not None)
            except (OSError, ValueError) as error:
                report(str(error))

        def submit():
            try:
                if not tracker.fresh(monotonic()):
                    raise ValueError("Wait for fresh camera measurements.")
                if gate is not None:
                    if not gate.ready(monotonic()):
                        raise ValueError("Wait for a steady mug in the marked pickup area.")
                    motion.start()
                    return
                motor = selected.get()
                axis = MOTOR_TO_SIM[motor]
                target = motor_target(mapping, motor, sliders[axis].get())
                measured_target = motor_target(mapping, motor, tracker.pose[axis])
                if abs(target - measured_target) > 5.0:
                    raise ValueError("Choose a target within 5° of the camera-measured position.")
                motion.start_single(motor, target)
            except (OSError, ValueError) as error:
                if motion.stages is not None and not motion.pending:
                    motion.stop("Command rejected. Motion disabled.")
                report(str(error))

        def stop():
            try:
                motion.stop("Stop requested. Verify at the physical arm.")
            except OSError as error:
                report(str(error))
                closing.set()

        ttk.Label(body, textvariable=camera).grid(row=6, column=0, columnspan=4, sticky="w", pady=5)
        ttk.Label(body, textvariable=tracking_status).grid(row=7, column=0, columnspan=4, sticky="w")
        ttk.Label(body, textvariable=status, wraplength=670).grid(row=8, column=0, columnspan=4, sticky="w")
        controls = ttk.Frame(body)
        controls.grid(row=9, column=0, columnspan=4, sticky="w", pady=8)
        if args.live:
            ttk.Button(controls, text="Capture reference pose", command=calibrate).pack(side="left", padx=3)
            cleared = tk.BooleanVar()
            ttk.Checkbutton(body, variable=cleared,
                            text="Arm supported, area clear, power cutoff available").grid(
                row=11, column=0, columnspan=4, sticky="w"
            )
            ttk.Label(body, text="First hand enable after boot may apply the hand startup pose.").grid(
                row=12, column=0, columnspan=4, sticky="w"
            )
            axes = set().union(*(row.keys() for row in waypoints.values())) if waypoints else (
                taught.keys() & observable_motors
            )
            remote = RemoteBench(args.host, args.channel, sorted(axes), password=password)
            stack.callback(remote.shutdown)
            motion = MugTransfer(remote, waypoints or {"sim": dict.fromkeys(axes, 0.0)}, taught, report)
            if not waypoints:
                selected = tk.StringVar(value=sorted(axes)[0])
                ttk.Combobox(controls, textvariable=selected, values=sorted(axes),
                             state="readonly", width=10).pack(side="left", padx=3)
            ttk.Button(controls, text="Enable motion", command=enable).pack(side="left", padx=3)
            ttk.Button(controls, text="Start mug transfer" if waypoints else "Send selected joint",
                       command=submit).pack(side="left", padx=3)
            ttk.Button(controls, text="Stop", command=stop).pack(side="left", padx=3)
            root.bind("<Escape>", lambda _event: stop())
            report("Waiting for Orin. Capture the reference pose before enabling.")

        writer = None
        if args.log:
            args.log.parent.mkdir(parents=True, exist_ok=True)
            file = stack.enter_context(args.log.open("x", encoding="utf-8", newline=""))
            writer = csv.writer(file)
            writer.writerow(["time_s", "camera_age_s", "fresh", "source"] + [
                f"{kind}_{axis}_deg" for kind in ("target", "camera", "error") for axis in ARM_AXES
            ])

        print("Camera arm twin ready.", flush=True)
        while not closing.is_set() and p.isConnected():
            if not args.no_camera:
                frame, depth = frames.poll(rgb, depth_queue)
                if frame is not None:
                    raw = frame.latest_frame
                    last_frame = frame.received_at_s
                    height, width = raw.shape[:2]
                    if robot_view:
                        image = raw.copy()
                        observation = {}
                        add_cup_tracking(raw, image, observation, cup_detector, cv2, mirrored=False)
                        layout = robot_geometry(cv2, raw)
                        last_positions = None
                        progress = "Looking for the orange arm and hand"
                        if layout is not None:
                            _, landmarks = layout
                            last_positions = depth_landmarks(
                                landmarks, depth.depth_mm if depth is not None else None, (width, height), intrinsics,
                            )
                            if not args.live and tracker.reference is None and last_positions is not None:
                                try:
                                    tracker.calibrate(last_positions, reference)
                                except ValueError:
                                    pass  # Wait for the next matched frame.
                            tracker.observe(last_positions, last_frame)
                            pixels = np.rint(landmarks).astype(np.int32)
                            cv2.polylines(image, [pixels], False, (70, 235, 70), 2)
                            for point, label in zip(pixels, ("Shoulder", "Elbow", "Wrist", "Hand"), strict=True):
                                x, y = map(int, point)
                                cv2.circle(image, (x, y), 5, (70, 235, 70), -1)
                                cv2.putText(image, label, (max(0, x - 82), max(16, y - 9)),
                                            cv2.FONT_HERSHEY_SIMPLEX, .48, (70, 235, 70), 1, cv2.LINE_AA)
                            progress = (
                                "Robot located. Waiting for matching joint depth." if last_positions is None
                                else "Robot and depth ready. Capture the reference." if tracker.reference is None
                                else "Robot landmarks and depth"
                            )
                    else:
                        image, progress, _, observation = analyze_frame(
                            raw, None, pose_model, mp, cv2, np, "left",
                            hands=hands, cup_detector=cup_detector,
                        )
                        tracked = interactive_control_targets(observation.get("angles_deg"))
                        if tracked:
                            camera_pose, camera_stamp = tracked, last_frame
                    if gate:
                        gate.observe(observation["cup_detections"], width, height, last_frame, monotonic())
                        color = (0, 220, 0) if gate.ready(monotonic()) else (0, 180, 255)
                        cv2.circle(image, (round(width * center[0]), round(height * center[1])),
                                   round(radius * min(width, height)), color, 2)
                        progress += f" | {gate.status}"
                    tracking_status.set(progress)
                    cv2.imshow(CAMERA_WINDOW, image)
                if cv2.waitKey(1) & 0xFF == 27 or (last_frame is not None and
                        cv2.getWindowProperty(CAMERA_WINDOW, cv2.WND_PROP_VISIBLE) < 1):
                    closing.set()
            now = monotonic()
            measured, stamp = (tracker.pose, tracker.stamp) if robot_view else (camera_pose, camera_stamp)
            fresh = stamp is not None and 0 <= now - stamp < POSE_AGE
            if motion is not None:
                if motion.stages is not None and not fresh:
                    motion.stop("Camera measurement became stale. Stop requested.")
                motion.tick()
            for axis, scale in sliders.items():
                target_pose[axis] = float(scale.get())
            if motion is not None and waypoints:
                for motor, value in motion.commanded.items():
                    axis = MOTOR_TO_SIM.get(motor)
                    if axis:
                        target_pose[axis] = simulator_target(mapping, motor, value)
                        slider_values[axis].set(target_pose[axis])
            source = ("Robot RGB + stereo" if robot_view else "MediaPipe") if measured else ""
            if args.no_camera:
                camera.set("Camera off. Simulator preview.")
            elif fresh:
                camera.set(f"Camera estimate from {source}.")
            elif measured:
                camera.set(f"{source} estimate stale. Showing last pose.")
            else:
                camera.set("Waiting for camera to find the arm.")
            delta = {}
            for axis, (measurement_label, error) in labels.items():
                value = (measured or {}).get(axis)
                if value is not None and fresh:
                    delta[axis] = value - target_pose[axis]
                measurement_label.set(
                    "Unobserved" if value is None else f"{value:.1f}" + ("" if fresh else " (stale)")
                )
                error.set(f"{delta[axis]:+.1f}" if axis in delta else "—")
            measured_pose = {**reference, **measured} if measured else None
            display.draw(target_pose, measured_pose, fresh)
            if writer and (last_logged is None or now - last_logged >= 0.1):
                writer.writerow([round(now - started, 4), round(now - stamp, 4) if stamp is not None else "",
                                 int(fresh), source] + [
                    round(values[axis], 3) if axis in values else ""
                    for values in (target_pose, (measured or {}) if fresh else {}, delta)
                    for axis in ARM_AXES
                ])
                file.flush()
                last_logged = now
            root.update()
            closing.wait(0.02)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", type=Path)
    parser.add_argument("--tracking-source", choices=("robot", "recording"), default="robot")
    parser.add_argument("--axis-map", type=Path)
    parser.add_argument("--plan", type=Path)
    parser.add_argument("--log", type=Path)
    parser.add_argument("--no-camera", action="store_true")
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--host", default="")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.video and (args.live or args.no_camera or args.log or args.tracking_source != "robot"):
        parser.error("Video replay uses robot tracking only, without physical control, preview mode or CSV.")
    if args.live and (not args.host.strip() or args.axis_map is None or args.no_camera):
        parser.error("Live mode needs an Orin host, axis map and camera.")
    if args.live and args.tracking_source != "robot":
        parser.error("Choose robot RGB tracking for physical control.")
    if args.plan and not args.live:
        parser.error("Select physical mode to share the taught mug sequence with the robot.")
    if args.password_stdin and not args.live:
        parser.error("SSH credentials are only used in physical mode.")
    password = read_password() if args.password_stdin else None
    closing = Event()
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=closing.set)
    try:
        if args.video:
            from aurora.robot.video_twin import play_video

            play_video(args.video, closing)
            return 0
        run(args, password, closing)
    except (ImportError, OSError, RuntimeError, ValueError, tk.TclError) as error:
        print(f"Camera arm twin: {error}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
