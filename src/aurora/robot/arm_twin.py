# Majd, Christian
"""Show camera-measured motion beside simulator commands and run taught robot moves."""

import argparse
import csv
import tkinter as tk
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from math import pi
from pathlib import Path
from threading import Event
from time import monotonic
from tkinter import ttk

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.axis_mapping import (
    ARM_AXES,
    MOTOR_TO_SIM,
    SIM_TO_MOTOR,
    feedback_estimates,
    load_mapping,
    motor_target,
    simulator_target,
    validate_waypoint_mapping,
)
from aurora.robot.can_protocol import MOTOR_AXES
from aurora.robot.mug_pickup import PickupGate
from aurora.robot.mug_transfer import MugTransfer, load_plan
from aurora.robot.orin_connection import RemoteBench, add_live_arguments
from aurora.robot.pose_review import memory_window
from aurora.robot.reference_check import ReturnCheck, camera_deltas
from aurora.robot.ssh_password import read_password
from aurora.robot.taught_limits import load_profile
from aurora.robot.twin_overlay import CupMarker, RobotOverlay, show_fingers
from aurora.sensors.camera.cup_detection import CupDetector
from aurora.sensors.camera.front_arm_pose import FrontArmPose, depth_landmarks
from aurora.sensors.camera.hand_tracking import ArmHandTracker
from aurora.sensors.camera.oak_camera import (
    TWIN_MODES,
    open_camera,
    require_pose_model,
)
from aurora.sensors.camera.oak_tracking import analyze_frame
from aurora.sensors.camera.rgb_arm_pose import MEASURED_AXES, POSE_AGE
from aurora.sensors.fusion import interactive_control_targets
from aurora.simulation.interactive.settings import LEFT_ARM_LIMITS_DEG, LOWERED_POSE_DEG

CAMERA_WINDOW = "AURORA | RGB arm tracking"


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
            self.cup = CupMarker(p, p.getBasePositionAndOrientation(self.bodies[1][0])[0])
        except BaseException:
            p.disconnect()
            raise

    def draw(self, commanded, measured, fresh, overlay=None):
        from aurora.simulation.interactive.arm_control import set_pose, sync_to_pybullet

        for (body, joints), pose in zip(self.bodies, (commanded, measured), strict=True):
            if pose is not None:
                set_pose(self.arm, pose)
                sync_to_pybullet(self.arm, body, joints, self.p, use_motors=False)
        self.cup.update(overlay.cup if overlay else None)
        if overlay is not None and overlay.curls is not None:
            body, joints = self.bodies[1]
            show_fingers(self.p, body, joints, overlay.curls)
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

def run(args, password, closing):
    import cv2
    import numpy as np
    import pybullet as p

    mapping = load_mapping(args.axis_map) if args.axis_map else None
    reference = ({axis: mapping[SIM_TO_MOTOR[axis]]["sim_zero"] for axis in ARM_AXES}
                 if mapping else dict(LOWERED_POSE_DEG))
    center, radius, waypoints = load_plan(args.plan) if args.plan else (None, 0.07, None)
    observable_motors = {SIM_TO_MOTOR[axis] for axis in MEASURED_AXES}
    if args.live and not waypoints:
        taught = load_profile(args.host, args.channel)
        axes = sorted(taught.keys() & observable_motors)
        if not axes:
            raise ValueError("Teach shoulder up/down or elbow travel before opening RGB control.")
    if waypoints is not None:
        validate_waypoint_mapping(mapping, waypoints)
    robot_view = args.tracking_source == "robot"
    gate = PickupGate(center, radius) if waypoints else None
    tracker = FrontArmPose(args.depth_mode)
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
            frames, rgb, depth_queue, intrinsics = open_camera(stack, stereo=robot_view, mode=args.depth_mode if robot_view else None)
            cv2.namedWindow(CAMERA_WINDOW)
            stack.callback(cv2.destroyAllWindows)
        cup_detector = None if args.no_camera else CupDetector(cv2, np, threshold=0.35 if gate else 0.25)
        if cup_detector is not None:
            stack.callback(cup_detector.close)
            if cup_detector.status != "ready":
                raise ValueError("The bundled cup detection model is missing.")

        overlay = None
        reference_frames = []
        if robot_view and not args.no_camera:
            pool = None if gate else stack.enter_context(ThreadPoolExecutor(max_workers=1))
            overlay = RobotOverlay(cup_detector, pool)
        labels = {}
        estimates = {}
        body = ttk.Frame(root, padding=12)
        body.pack(fill="both", expand=True)
        if args.live:
            ttk.Label(body, text="CAN estimate / error (°)").grid(row=0, column=4, padx=7)
            comparison = tk.StringVar()
            ttk.Label(body, textvariable=comparison, wraplength=800).grid(row=15, column=0, columnspan=5, sticky="w")
        sliders = {}
        slider_values = {}
        status = tk.StringVar(value="Simulation only")
        camera = tk.StringVar()
        tracking_status = tk.StringVar()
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
            if args.live:
                estimates[axis] = tk.StringVar(value="—")
                ttk.Label(body, textvariable=estimates[axis], width=22).grid(row=row, column=4)

        def report(message):
            status.set(message)
            print(message, flush=True)

        review = ttk.Frame(body)
        review.grid(row=16, column=0, columnspan=5, sticky="w", pady=5)
        ttk.Button(review, text="Joint memory…", command=lambda: memory_window(
            root, motion.remote.memory if motion else None, mapping)).pack(side="left")
        returns = None

        def toggle_tags():
            nonlocal returns
            try:
                returns = ReturnCheck(cv2) if tags.get() else None
            except (AttributeError, cv2.error):
                tags.set(False)
                report("This OpenCV installation lacks AprilTag detection.")
            record_button.configure(state="normal" if returns else "disabled", text="Set tag baseline")
            tag_status.set("")

        def record_tags():
            if motion and motion.state != "disabled":
                report("Disable motion and compare at the same stationary marks.")
                return
            try:
                row = returns.record(monotonic(), motion.readings if motion else {})
                record_button.configure(text="Record return")
                report(f"Saved {row['sample']} • {row['distance_mm']} mm from baseline • "
                       f"sample spread {row['spread_mm']} mm • {returns.path.name}")
            except (OSError, ValueError) as error:
                report(str(error))

        if robot_view and not args.no_camera:
            tags, tag_status = tk.BooleanVar(), tk.StringVar()
            ttk.Checkbutton(review, text="Wrist tags", variable=tags, command=toggle_tags).pack(side="left", padx=6)
            record_button = ttk.Button(review, text="Set tag baseline", command=record_tags, state="disabled")
            record_button.pack(side="left")
            ttk.Label(review, textvariable=tag_status).pack(side="left", padx=6)

        from aurora.robot.can_protocol import from_can_angle
        from aurora.robot.twin_learning import Follow, Preview, edit_map, fit_scale

        preview = None if args.live else Preview(body, report, monotonic)
        follow = None
        proposed = ({key: dict(row) for key, row in mapping.items()} if mapping else {
            key: {"sim_zero": reference[axis], "sim_per_robot": ""}
            for key, axis in MOTOR_TO_SIM.items()
        })
        samples = {key: [] for key in observable_motors}
        stable = {key: [] for key in observable_motors}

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
                for key in samples:
                    samples[key].clear()
                    stable[key].clear()
                    proposed[key] = dict(mapping[key])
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
                motion.enable(check_plan=waypoints is not None, reference_confirmed=True)
            except (OSError, ValueError) as error:
                report(str(error))

        def submit():
            if follow and (drag.get() or follow.axis):
                report("Turn off Follow slider before sending a single step.")
                return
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
                if follow:
                    pressed.clear()
                    follow.axis = None
                    follow.history.clear()
                    drag.set(False)
                motion.stop("Stop requested. Verify at the physical arm.")
            except OSError as error:
                report(str(error))
                closing.set()

        ttk.Label(body, textvariable=camera).grid(row=6, column=0, columnspan=4, sticky="w", pady=5)
        ttk.Label(body, textvariable=tracking_status).grid(row=7, column=0, columnspan=4, sticky="w")
        ttk.Label(body, textvariable=status, wraplength=670).grid(row=8, column=0, columnspan=4, sticky="w")
        controls = ttk.Frame(body)
        controls.grid(row=9, column=0, columnspan=4, sticky="w", pady=8)
        if not args.live:
            ttk.Button(controls, text="Create / edit axis map…",
                       command=lambda: edit_map(root, proposed, report)).pack(side="left")
        if args.live:
            ttk.Button(controls, text="Capture reference pose", command=calibrate).pack(side="left", padx=3)
            cleared = tk.BooleanVar()
            ttk.Checkbutton(body, variable=cleared,
                            text="Physical reference checked, arm supported, area clear, cutoff available").grid(
                row=11, column=0, columnspan=4, sticky="w"
            )
            ttk.Label(body, text="First hand enable after boot may apply the hand startup pose.").grid(
                row=12, column=0, columnspan=4, sticky="w"
            )
            if waypoints:
                motion = MugTransfer.connect(stack, args.host, args.channel, password, waypoints, report)
            else:
                remote = RemoteBench(args.host, args.channel, axes, password=password)
                stack.callback(remote.shutdown)
                motion = MugTransfer(remote, {"sim": dict.fromkeys(axes, 0.0)}, taught, report)
                selected = tk.StringVar(value=axes[0])
                ttk.Combobox(controls, textvariable=selected, values=axes,
                             state="readonly", width=10).pack(side="left", padx=3)
            ttk.Button(controls, text="Enable motion", command=enable).pack(side="left", padx=3)
            ttk.Button(controls, text="Start mug transfer" if waypoints else "Send selected joint",
                       command=submit).pack(side="left", padx=3)
            ttk.Button(controls, text="Stop", command=stop).pack(side="left", padx=3)
            root.bind("<Escape>", lambda _event: stop())
            report("Waiting for Orin. Capture the reference pose before enabling.")

        if args.live and not waypoints:
            follow = Follow(motion, mapping)
            drag, correct = tk.BooleanVar(), tk.BooleanVar()
            bar = ttk.Frame(body)
            bar.grid(row=13, column=0, columnspan=4, sticky="w")
            note = tk.StringVar(value="Follow moves only the selected joint while dragging. Release to stop.")
            ttk.Label(body, textvariable=note, wraplength=670).grid(row=14, column=0, columnspan=4, sticky="w")

            pressed = {}

            def release(_event=None):
                pressed.clear()
                try:
                    follow.release()
                except OSError:
                    stop()

            def begin(axis):
                if not drag.get():
                    return
                release()
                if (motion.state != "enabled" or motion.stages is not None
                        or selected.get() != SIM_TO_MOTOR[axis] or not motion.stream.supported):
                    report("Select this joint and enable idle motion with the updated Orin kit.")
                    return "break"
                pressed[axis] = sliders[axis].get()

            def dragged(axis):
                if axis in pressed and sliders[axis].get() != pressed[axis]:
                    follow.axis = axis

            def sample():
                key = selected.get()
                rows = stable[key]
                if (motion.state != "disabled" or len(rows) < 5
                        or monotonic() - rows[-1][0] > .2 or rows[-1][0] - rows[0][0] < .45
                        or np.ptp([r[1] for r in rows]) > .1 or np.ptp([r[2] for r in rows]) > .8):
                    report("Disable motion and hold a steady tracked pose for one second.")
                    return
                x, y = np.median(np.asarray(rows)[:, 1:], axis=0)
                if any(abs(x - old) < .75 for old, _ in samples[key]):
                    report("Choose a different stationary angle.")
                    return
                samples[key].append((x, y))
                note.set(f"{key} • {len(samples[key])} samples • CAN {x:.2f}° • camera change {y:.2f}°")
                try:
                    gain, residual = fit_scale(samples[key], mapping[key]["sim_per_robot"])
                except ValueError as exc:
                    proposed[key] = dict(mapping[key])
                    report(str(exc))
                    return
                proposed[key]["sim_per_robot"] = gain
                report(f"{key} fitted scale {gain:.3f}, RMS error {residual:.2f}°. Save map for the next run.")

            ttk.Checkbutton(bar, text="Follow slider", variable=drag, command=release).pack(side="left")
            ttk.Checkbutton(bar, text="Camera trim ±0.5°", variable=correct, command=release).pack(side="left")
            ttk.Button(bar, text="Sample calibration", command=sample).pack(side="left")
            ttk.Button(bar, text="Review / save map…",
                       command=lambda: edit_map(root, proposed, report)).pack(side="left")
            for axis, slider in sliders.items():
                slider.bind("<ButtonPress-1>", lambda event, a=axis: begin(a))
                slider.bind("<B1-Motion>", lambda event, a=axis: root.after_idle(dragged, a))
                slider.bind("<ButtonRelease-1>", release)
            root.bind("<FocusOut>", lambda event: root.after_idle(
                lambda: release() if root.focus_displayof() is None else None))

        writer = None
        if args.log:
            args.log.parent.mkdir(parents=True, exist_ok=True)
            file = stack.enter_context(args.log.open("x", encoding="utf-8", newline=""))
            writer = csv.writer(file)
            writer.writerow(["time_s", "camera_age_s", "fresh", "source"] + [
                f"{kind}_{axis}_deg" for kind in ("target", "camera", "error", "can_est", "can_error")
                for axis in ARM_AXES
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
                        depth_mm = depth.depth_mm if depth is not None else None
                        if returns:
                            returns.observe(raw, depth_mm, intrinsics, last_frame)
                        landmarks, observation = overlay.update(raw, image, depth_mm, intrinsics)
                        last_positions = None
                        progress = "Looking for the orange arm and hand"
                        if landmarks is not None:
                            last_positions = depth_landmarks(landmarks, depth_mm, (width, height), intrinsics)
                            if not args.live and tracker.reference is None and last_positions is not None:
                                # Ignore transient startup depth before choosing the lowered reference.
                                reference_frames.append(last_positions)
                                if len(reference_frames) >= 5:
                                    try:
                                        tracker.calibrate(np.median(reference_frames, axis=0), reference)
                                    except ValueError:
                                        reference_frames.pop(0)
                            tracker.observe(last_positions, last_frame)
                            if tracker.stamp == last_frame:
                                progress = "Robot landmarks and depth"
                            elif tracker.reference is None and last_positions is not None and args.live:
                                progress = "Capture the lowered reference"
                            else:
                                progress = "Waiting for valid joint depth"
                        progress += f" | {overlay.status} | {args.depth_mode}"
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
            measured, stamp = (tracker.display_pose, tracker.stamp) if robot_view else (camera_pose, camera_stamp)
            fresh = stamp is not None and 0 <= now - stamp < POSE_AGE
            if motion is not None:
                if motion.stages is not None and not fresh:
                    motion.stop("Camera measurement became stale. Stop requested.")
                motion.tick()
            v11_replay = (preview and preview.rollout and preview.rollout.wrist is not None
                          and (preview.start is not None or preview.complete))
            if preview:
                for axis in ("shoulder_y", "elbow_x"):
                    upper = 90 if v11_replay else LEFT_ARM_LIMITS_DEG[axis].upper
                    if float(sliders[axis]["to"]) != upper:
                        sliders[axis].configure(to=upper)
                preview.update(now, tracker, slider_values)
            if follow:
                for key in motion.axes:
                    axis = MOTOR_TO_SIM[key]
                    rows = stable[key]
                    reading, stamp_can = motion.readings.get(key, (None, -float("inf")))
                    if (not fresh or now - stamp_can > .2 or motion.state != "disabled"
                            or abs(stamp - stamp_can) > .2):
                        rows.clear()
                    elif not rows or rows[-1][0] < stamp:
                        rows.append((stamp, from_can_angle(key, reading["angle"]), tracker.pose[axis] - reference[axis]))
                        rows[:] = [row for row in rows if stamp - row[0] <= .9]
                if follow.axis:
                    try:
                        if SIM_TO_MOTOR[follow.axis] != selected.get():
                            raise ValueError("Selection changed. Stopping slider control.")
                        follow.update(now, tracker, sliders[follow.axis].get(), correct.get())
                    except (ValueError, OSError) as exc:
                        stop()
                        report(str(exc))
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
            controller = feedback_estimates(motion.readings, mapping, now) if motion else {}
            if returns:
                tag_status.set(returns.label(now))
            if motion:
                residuals = camera_deltas(measured, controller, fresh)
                values = "    ".join(f"{key} {value:+.1f}°" for key, value in residuals.items())
                memory = motion.remote.memory
                comparison.set(memory.error or f"{memory.status}  •  Camera − CAN estimate    {values or 'Waiting for paired readings'}")
            can_delta = {axis: value - target_pose[axis] for axis, value in controller.items()}
            for axis, label in estimates.items():
                label.set(f"{controller[axis]:.1f}  /  {can_delta[axis]:+.1f}" if axis in controller else "—")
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
            frame_fresh = last_frame is not None and 0 <= now - last_frame < POSE_AGE
            display.draw(target_pose, measured_pose, fresh, overlay if frame_fresh else None)
            if v11_replay:
                # The V11 model has extra travel on two joints. Only override the
                # offline target illustration, never the measured arm or CAN limits.
                target_body, target_joints = display.bodies[0]
                for axis in ("shoulder_y", "elbow_x"):
                    p.resetJointState(target_body, target_joints[axis], target_pose[axis] * pi / 180)
            if preview and preview.grip is not None:
                show_fingers(p, *display.bodies[0], (preview.grip,) * 3)
            if writer and (last_logged is None or now - last_logged >= 0.1):
                writer.writerow([round(now - started, 4), round(now - stamp, 4) if stamp is not None else "",
                                 int(fresh), source] + [
                    round(values[axis], 3) if axis in values else ""
                    for values in (target_pose, (measured or {}) if fresh else {}, delta, controller, can_delta)
                    for axis in ARM_AXES
                ])
                file.flush()
                last_logged = now
            root.update()
            closing.wait(0.02)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--depth-mode", choices=TWIN_MODES, default="balanced")
    parser.add_argument("--video", type=Path)
    parser.add_argument("--tracking-source", choices=("robot", "recording"), default="robot")
    parser.add_argument("--axis-map", type=Path)
    parser.add_argument("--plan", type=Path)
    parser.add_argument("--log", type=Path)
    parser.add_argument("--no-camera", action="store_true")
    add_live_arguments(parser)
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
