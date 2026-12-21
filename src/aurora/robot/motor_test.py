# Christian, Majd
"""LIMB manual CAN panel for the desktop, with demo and verified bench modes."""

import argparse
import math
import struct
import time
import tkinter as tk
from queue import Empty, SimpleQueue
from threading import Event
from tkinter import messagebox, ttk

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.can_protocol import (
    ADJUSTABLE_LIMITS_PROTOCOL_VERSION,
    AXES,
    BENCH_PROTOCOL_VERSION,
    CAN_PAUSED_PREFIX,
    DEFAULT_JOINT_SPEED_DPS,
    ELBOW_BLOCKED_STATES,
    FEEDBACK_TIMEOUT,
    FINGER_POSES,
    JOG_STEP_DEG,
    MAX_ABS_TARGET_DEG,
    MAX_JOINT_SPEED_DPS,
    MAX_TRAVEL_DEG,
    MOTOR_AXES,
    ONE_SIDED_ARM_AXES,
    POSE_PROTOCOL_VERSION,
    SERVO_AXES,
    SERVO_JOG_PROTOCOL_VERSION,
    SERVO_LIMITS,
    SERVO_PWM_RANGE,
    axis_sign,
    check_operator_arm_target,
    from_can_angle,
    jog_target,
    joint_limits,
    move_timeout,
    payload,
    servo_payload,
    to_can_angle,
)
from aurora.robot.manual_homing import HomingPanel, checked_offsets
from aurora.robot.mug_home import save_home
from aurora.robot.orin_connection import RemoteBench, add_live_arguments
from aurora.robot.pose_review import ask_reference, memory_window
from aurora.robot.servo_angles import PWM_JOG_US, PWM_TOLERANCE_US, angle_from_pwm, pwm_from_angle
from aurora.robot.ssh_password import read_password
from aurora.robot.taught_limits import (
    arm_bounds,
    check_arm_target,
    check_servo_target,
    load_profile,
    save_range,
    servo_angle_bounds,
)

JOG_KEYS = {
    "elbow": ("Down", "Up"),
    "updown": ("s", "w"),
    "leftright": ("d", "a"),
    "upper": ("q", "e"),
}


def read_number(value, name):
    value = value.strip()
    if not value:
        raise ValueError(f"Enter {name}.")
    try:
        return float(value.replace(",", "."))
    except ValueError as error:
        raise ValueError(f"Enter a number for {name}.") from error


def main():
    p = argparse.ArgumentParser(description=__doc__)
    add_live_arguments(p)
    p.add_argument("--verified", nargs="+", choices=tuple(MOTOR_AXES), default=[])
    p.add_argument("--feedback", choices=("measured", "estimated"), default="estimated")
    p.add_argument("--manual-zero", action="store_true", help="Use a manually chosen estimated zero")
    a = p.parse_args()
    if a.live and not a.host.strip():
        p.error("Live motion requires an Orin SSH host and the motion-session firmware.")
    if a.live and not a.verified:
        p.error("Live mode requires --verified with bench-validated axes.")
    if a.manual_zero and (not a.live or a.feedback != "estimated"):
        p.error("--manual-zero requires estimated live feedback.")
    if a.password_stdin and not a.live:
        p.error("A password requires a live connection to Orin.")
    root = tk.Tk()
    root.title("AURORA | Motor controls")
    root.resizable(False, True)
    remote = None
    password = None
    if a.live:
        if not a.manual_zero and not messagebox.askyesno(
            "Bench safety",
            "Confirm isolated test bench, matching bench firmware, unloaded joints, independent power cutoff, the selected feedback profile active and no person attached to the robot.\n\nProceed with live CAN?",
        ):
            root.destroy()
            return
        try:
            password = read_password() if a.password_stdin else None
        except Exception as exc:
            messagebox.showerror("CAN unavailable", str(exc), parent=root)
            root.destroy()
            return
    use_entered_targets = a.manual_zero or not a.live
    zero_offsets = {}
    servo_zero_offsets = {}
    arm_steps = {}
    draft_limits = {}
    step_mode = tk.BooleanVar(value=False)
    step_jog = tk.StringVar(value="50")
    calibration_reference = {}
    teaching_axis = None
    try:
        taught = load_profile(a.host, a.channel) if a.live else {}
    except (ValueError, OSError) as exc:
        messagebox.showerror("Robot limits unavailable", str(exc), parent=root)
        root.destroy()
        return
    servo_readings = {}
    servo_jogs_pending = {}
    expanded_pwm = tk.BooleanVar(value=False)
    pending_stops = set()
    travel_setting = tk.StringVar(value=f"{MAX_ABS_TARGET_DEG:g}")
    speed_setting = tk.StringVar(value=f"{DEFAULT_JOINT_SPEED_DPS:g}")
    speed_caps = {key: MAX_JOINT_SPEED_DPS for key in AXES}
    memory_status = tk.StringVar(value="Unknown • Check physical marks before enabling")
    header = ttk.Frame(root)
    header.grid(row=0, column=0, columnspan=6, sticky="ew", padx=8, pady=10)
    title = "Live motor controls" if a.live else "Motor controls preview"
    ttk.Label(
        header,
        text=title,
        font=("TkDefaultFont", 13, "bold"),
    ).pack(side="left")
    zero_button = None
    target_heading = tk.StringVar(value="Target (deg)")
    for col, title in enumerate(
        ("Motor", "Estimated angle / output", "", "Speed (deg/s)", "Jog − / +", "Stop")
    ):
        label = ttk.Label(root, text=title) if col != 2 else ttk.Label(root, textvariable=target_heading)
        label.grid(row=1, column=col, padx=8)
    fields, readings = {}, {}
    status = tk.StringVar(
        value=(
            "Connecting to Orin..."
            if a.live
            else "Use the jog buttons or enter absolute targets."
        )
    )
    log_panel = ttk.Frame(root)
    log_panel.columnconfigure(0, weight=1)
    log_panel.rowconfigure(0, weight=1)
    log = tk.Text(log_panel, width=86, height=8, state="disabled", wrap="word")
    log.grid(row=0, column=0, sticky="nsew")
    log_scroll = ttk.Scrollbar(log_panel, orient="vertical", command=log.yview)
    log_scroll.grid(row=0, column=1, sticky="ns")
    log.configure(yscrollcommand=log_scroll.set)
    readiness = tk.StringVar()
    active = {}
    jog_buttons = {}
    hand_buttons = []
    remote_ready = False
    motion_session_state = "disabled"
    enable_motion_button = None
    homing = home_button = None
    home_supported = not a.live
    elbow_state = None
    elbow_steps = None
    remote_version = 0
    remote_reported_fault = False
    remote_problem = None
    pause_token = None
    reconnect_button = None
    closing = Event()
    from aurora.robot.target_stream import TargetStream

    held_jogs = {}
    stream = TargetStream()
    continuous = tk.BooleanVar(value=False)
    control_commands = SimpleQueue()
    enable_ctrl_break_as_interrupt(
        stdin_stop=True, on_stop=closing.set,
        on_command=control_commands.put if a.live else None,
    )

    def write(s):
        print(s, flush=True)
        follow_tail = log.yview()[1] >= 0.999
        log.configure(state="normal")
        log.insert("end", s + "\n")
        if follow_tail:
            log.see("end")
        log.configure(state="disabled")

    def log_target(key, raw_target, speed, verb):
        label, ident, _, _ = MOTOR_AXES[key]
        target = (raw_target - servo_zero_offsets.get(key, 0) if key in SERVO_AXES
                  else from_can_angle(key, raw_target, zero=zero_offsets.get(key, 0)))
        write(f"{label}: {verb} {target:.2f}° at {speed:g}°/s (CAN 0x{ident:03X}, {raw_target:.2f}°).")

    def stop(keys):
        if a.live and not remote_ready:
            return
        requested = False
        failed = []
        for key in keys:
            held_jogs.pop(key, None)
            stream.forget(key)
            if a.live and key not in a.verified:
                continue
            requested = True
            try:
                if remote:
                    remote.send("stop", axis=key)
                label, _, ident, _ = MOTOR_AXES[key]
                write(f"{label}: STOP requested (CAN 0x{ident:03X}).")
                if a.manual_zero and remote:
                    pending_stops.add(key)
                active.pop(key, None)
            except Exception as exc:
                failed.append(key)
                write(f"STOP TX FAILED {key}: {exc}")
        if a.live and requested:
            status.set(
                "STOP frame requested. Check that the joint stopped."
                if not failed
                else "STOP failed: use physical power cutoff!"
            )
        elif not a.live:
            status.set("Preview stopped.")
        update_start_button()

    def fresh_angle(key):
        label, _, _, report = AXES[key]
        measured, stamp = readings.get(key, (math.nan, 0))
        if not math.isfinite(measured) or time.monotonic() - stamp >= FEEDBACK_TIMEOUT:
            raise ValueError(f"Waiting for {label} CAN feedback (0x{report:03X}).")
        return measured

    def available_angle(key):
        label = AXES[key][0]
        if key not in a.verified:
            raise ValueError(f"{label} is not enabled for this bench session.")
        if a.live and not remote_ready:
            raise ValueError(remote_problem or "Connecting to Orin.")
        if a.manual_zero and remote and remote_version < BENCH_PROTOCOL_VERSION:
            raise ValueError("Update the offline Orin kit to enable motion.")
        angle = fresh_angle(key)
        if a.manual_zero and abs(angle) > MAX_TRAVEL_DEG[key] + 0.01:
            raise ValueError(f"{label} is outside the ESP32 bench range.")
        return angle

    def live_angle(key):
        if key == "elbow" and elbow_state in ELBOW_BLOCKED_STATES:
            raise ValueError(f"Elbow: {elbow_state}. Restore its reference before restarting the elbow ESP32.")
        angle = available_angle(key)
        if key in pending_stops:
            raise ValueError(f"Waiting for {AXES[key][0]} STOP to be submitted on Orin.")
        return angle

    def can_zero_arm():
        return not (active or pending_stops or held_jogs or servo_jogs_pending)

    def servo_output_angle(key, pulse, lower, upper):
        angle = angle_from_pwm(key, pulse, lower, upper)
        return min(SERVO_LIMITS[key][0], max(0.0, angle))

    def zero_pose():
        if not can_zero_arm():
            status.set("Wait until every motor is stationary before setting zero.")
            return
        offsets = available_offsets()
        try:
            if (AXES.keys() & set(a.verified)) - offsets.keys():
                raise ValueError("Waiting for fresh angle reports from every enabled arm joint.")
            servo_offsets = {
                key: servo_output_angle(key, *fresh_servo_pwm(key)[:3])
                for key in a.verified if key in SERVO_AXES
            }
        except ValueError as exc:
            status.set(str(exc))
            return
        zero_offsets.update(offsets)
        servo_zero_offsets.update(servo_offsets)
        for key, offset in offsets.items():
            # A previously confirmed calibration reference stays fixed when changing working zero.
            if key not in calibration_reference:
                calibration_reference[key] = offset
                draft_limits.pop(key, None)
        for key in a.verified:
            fields[key][2].set("")
            fields[key][1].set("0.00°")
        status.set("Current pose set to 0° for every enabled joint.")
        update_start_button()

    def available_offsets():
        offsets = {}
        for key in (axis for axis in a.verified if axis in AXES):
            try:
                offsets[key] = available_angle(key)
            except ValueError:
                continue
        return offsets

    def complete(key, angle):
        active.pop(key, None)
        relative = from_can_angle(key, angle, zero=zero_offsets.get(key, 0))
        status.set(f"{AXES[key][0]} reached {relative:.2f}° ({a.feedback} feedback).")

    def arm_limits(key):
        travel, speed_limit = joint_limits(
            key,
            read_number(travel_setting.get(), "an arm travel limit"),
            read_number(speed_setting.get(), "an arm speed cap"),
        )
        if remote and remote_version < ADJUSTABLE_LIMITS_PROTOCOL_VERSION and (
            travel > MAX_ABS_TARGET_DEG or speed_limit > DEFAULT_JOINT_SPEED_DPS
        ):
            raise ValueError("Update the Orin helper before increasing arm limits.")
        return {"travel": travel, "speed_limit": min(speed_limit, speed_caps[key])}

    def calibrated_arm_reference(key):
        if key not in calibration_reference:
            raise ValueError(f"Confirm the calibration reference for {AXES[key][0]} in Teach limits.")
        return calibration_reference[key]

    def require_motion_session():
        if homing:
            raise ValueError("Manual homing is open. Normal commands are locked.")
        if a.live and motion_session_state != "enabled":
            raise ValueError("Confirm the reference pose and select Enable motion first.")

    def arm_command(key, target, speed, angle, limits):
        require_motion_session()
        check_operator_arm_target(key, from_can_angle(key, target, zero=zero_offsets.get(key, 0)))
        if key in taught:
            check_arm_target(key, taught[key], calibrated_arm_reference(key), target)
        return encode_arm_command(key, target, speed, angle, limits)

    def encode_arm_command(key, target, speed, angle, limits):
        data = payload(target, speed, **limits)
        timeout = move_timeout(abs(target - angle), speed)
        if step_mode.get():
            limits = {**limits, "target_steps": round(target * current_step_scale(key))}
        return key, data, timeout, limits

    def submit(commands):
        try:
            grouped = remote and remote_version >= POSE_PROTOCOL_VERSION and len(commands) > 1
            pose = []
            for key, data, timeout, limits in commands:
                target, speed = struct.unpack("<ff", data)
                if remote and remote_version < ADJUSTABLE_LIMITS_PROTOCOL_VERSION:
                    limits = {}
                if a.live:
                    active[key] = time.monotonic() + timeout + 0.5
                if grouped:
                    pose.append({"axis": key, "target": target, "speed": speed, **limits})
                else:
                    if remote:
                        remote.send("move", axis=key, target=target, speed=speed, **limits)
                    log_target(key, target, speed, "requested")
                if use_entered_targets:
                    fields[key][2].set("")
                if not a.live:
                    if key in AXES:
                        show_angle(key, target)
                    else:
                        fields[key][1].set(f"{target:.2f} (preview)")
            if grouped:
                remote.send("pose", targets=pose)
                for command in pose:
                    log_target(command["axis"], command["target"], command["speed"], "submitted")
        except Exception as exc:
            write(f"TX failed: {exc}")
            stop(list(active))
            return
        status.set("Movement requested." if a.live else "Preview updated.")

    def jog_command(key, direction):
        require_motion_session()
        if key in active:
            raise ValueError(f"{AXES[key][0]} is moving. Wait for its target or press Stop.")
        angle = live_angle(key) if a.live else readings.get(key, (0.0, 0))[0]
        if remote and remote_version < BENCH_PROTOCOL_VERSION:
            raise ValueError("Update the offline Orin kit to enable jog controls.")
        limits = arm_limits(key)
        requested_speed = read_number(fields[key][3].get(), f"a speed for {AXES[key][0]}")
        step = JOG_STEP_DEG
        scale = None
        if step_mode.get():
            count = read_number(step_jog.get(), "a jog step count")
            if not count.is_integer() or count <= 0:
                raise ValueError("Arm jog steps must be a positive whole number.")
            scale = current_step_scale(key)
            angle = round(angle * scale) / scale
            step = count / scale
        raw_direction = axis_sign(key) * direction
        jog_options = {"step": step, "tolerance": 0.0} if scale is not None else {}
        target = jog_target(angle, raw_direction, limits["travel"], **jog_options)
        if teaching_axis == key:
            calibrated_arm_reference(key)
            requested_speed = min(requested_speed, DEFAULT_JOINT_SPEED_DPS)
        elif key in taught:
            lower, upper = arm_bounds(key, taught[key], calibrated_arm_reference(key), limits["travel"])
            if lower > upper:
                raise ValueError("The taught range is outside the configured arm travel.")
            if target < lower or target > upper:
                # Never turn an outward jog into a larger move back into the range.
                boundary = min(upper, max(lower, target))
                if (boundary - angle) * (target - angle) <= 0 or abs(boundary - angle) > abs(target - angle):
                    raise ValueError(f"{AXES[key][0]} reached its taught limit.")
                target = boundary
        if scale is not None:
            raw_steps = target * scale
            rounding = math.floor if raw_direction > 0 else math.ceil
            target = rounding(round(raw_steps, 8)) / scale
            if target == angle:
                raise ValueError(f"{AXES[key][0]} is at its travel limit.")
        check_operator_arm_target(key, from_can_angle(key, target, zero=zero_offsets.get(key, 0)))
        return encode_arm_command(key, target, requested_speed, angle, limits)

    def servo_jog_ready(key, direction):
        if not a.live:
            return True
        if (motion_session_state != "enabled" or key not in a.verified or not remote_ready
                or remote_version < SERVO_JOG_PROTOCOL_VERSION
                or key in active or key in pending_stops or key in servo_jogs_pending or key not in servo_readings):
            return False
        pulse, lower, upper, stamp = servo_readings[key]
        if time.monotonic() - stamp > FEEDBACK_TIMEOUT:
            return False
        if expanded_pwm.get() and teaching_axis == key:
            lower, upper = SERVO_PWM_RANGE
        if key in servo_zero_offsets and key != "wrist":
            zero_pulse = pwm_from_angle(key, servo_zero_offsets[key], *servo_readings[key][1:3])
            upper = min(upper, math.floor(zero_pulse))
            if direction > 0 and pulse + PWM_JOG_US > upper:
                return False
        if key in taught and teaching_axis != key:
            lower, upper = max(lower, taught[key][0]), min(upper, taught[key][1])
            if direction > 0:
                return pulse + PWM_JOG_US <= upper
            return pulse - PWM_JOG_US - PWM_TOLERANCE_US >= lower
        # LEDC's 13-bit counter quantizes the displayed pulse by a few microseconds.
        return pulse < upper - PWM_TOLERANCE_US if direction > 0 else pulse > lower + PWM_TOLERANCE_US

    def jog(key, direction):
        if key in SERVO_AXES:
            if key in servo_jogs_pending:
                return
            if not servo_jog_ready(key, direction):
                held_jogs.pop(key, None)
            elif remote is not None:
                try:
                    remote.send(
                        "servo_jog", axis=key, direction=direction,
                        expanded=expanded_pwm.get() and teaching_axis == key,
                    )
                    pulse = servo_readings[key][0]
                    servo_jogs_pending[key] = pulse, direction, time.monotonic() + FEEDBACK_TIMEOUT
                    write(f"{SERVO_AXES[key][0]}: PWM jog requested from {pulse} µs. Waiting for hand feedback.")
                except OSError as error:
                    held_jogs.pop(key, None)
                    status.set(str(error))
            else:
                pulse = servo_readings.get(key, (1500,))[0] + direction * PWM_JOG_US
                low, high = SERVO_PWM_RANGE
                show_servo_pwm(key, min(high, max(low, pulse)), low, high)
            update_start_button()
            return
        try:
            command = jog_command(key, direction)
        except ValueError as exc:
            held_jogs.pop(key, None)
            status.set(str(exc))
        else:
            submit([command])
        update_start_button()

    def smooth_jog(key, direction, now):
        try:
            require_motion_session()
            if step_mode.get() or teaching_axis is not None:
                raise ValueError("Turn off continuous jog for step mode or teaching.")
            angle = live_angle(key)
            limits = arm_limits(key)
            speed = read_number(fields[key][3].get(), "a jog speed")
            if key not in taught:
                raise ValueError("Teach limits before using continuous jog.")
            reference = calibrated_arm_reference(key)
            low, high = arm_bounds(key, taught[key], reference, limits["travel"])
            sign = direction * axis_sign(key)
            goal = high if sign > 0 else low
            zero = zero_offsets.get(key, 0)
            if key in ONE_SIDED_ARM_AXES:
                boundary = zero + axis_sign(key) * (90 if direction > 0 else 0)
                goal = min(goal, boundary) if sign > 0 else max(goal, boundary)
            if (goal - angle) * sign <= .1:
                raise ValueError("Reached the jog limit.")
            stream.update(remote, key, now, readings[key], goal, speed, limits, taught[key], reference, zero)
            active[key] = now + .45
            status.set("Continuous jog. Release to stop.")
        except (OSError, ValueError) as exc:
            held_jogs.pop(key, None)
            if key in stream.started:
                stop([key])
            status.set(str(exc))

    def begin_hold(key, direction, trigger):
        if key in active:
            return
        if key in AXES and continuous.get():
            held_jogs[key] = direction, trigger, 0
            smooth_jog(key, direction, time.monotonic())
            return
        held_jogs[key] = direction, trigger, time.monotonic() + 0.25
        jog(key, direction)

    def end_hold(trigger):
        for key, (_, source, _) in list(held_jogs.items()):
            if source == trigger:
                del held_jogs[key]
                if key in stream.started:
                    stop([key])

    def mouse_press(event, key, direction):
        if not event.widget.instate(["disabled"]):
            event.widget.focus_set()
            begin_hold(key, direction, "mouse")
        return "break"

    for row, (key, (label, _, _, _)) in enumerate(MOTOR_AXES.items(), 2):
        servo = key in SERVO_AXES
        enabled = not a.live or key in a.verified
        selected = tk.BooleanVar(value=a.live and a.verified == [key])
        current = tk.StringVar(
            value="Disabled" if not enabled else
            ("Timed servo" if a.live else "PWM preview") if servo else
            "Waiting for CAN" if a.manual_zero else "--" if a.live else "0.0 (demo)"
        )
        target = tk.StringVar()
        speed = tk.StringVar(value="25.0" if servo else "1.0")
        display_label = f"{label} (0–90° from zero)" if key in ONE_SIDED_ARM_AXES else label
        cb = (
            ttk.Label(root, text=display_label)
            if use_entered_targets else ttk.Checkbutton(root, text=label, variable=selected)
        )
        cb.grid(row=row, column=0, sticky="w", padx=8, pady=2)
        ttk.Label(root, textvariable=current).grid(row=row, column=1)
        for column, variable in enumerate((target, speed), start=2):
            entry = tk.Entry(
                root, textvariable=variable, width=12, takefocus=enabled,
                state="normal" if enabled else "disabled", highlightthickness=1,
                highlightbackground="#aeb8c6", highlightcolor="#2760aa",
            )
            entry.grid(row=row, column=column, padx=8)
            if enabled:
                entry.bind("<Button-1>", lambda event: event.widget.focus_set())
                entry.bind("<Return>", lambda _, k=key: start_axis(k))
                entry.bind("<KP_Enter>", lambda _, k=key: start_axis(k))
        jog_row = ttk.Frame(root)
        jog_row.grid(row=row, column=4, padx=8)
        jog_buttons[key] = {}
        for direction, symbol, shortcut in zip((-1, 1), ("−", "+"), JOG_KEYS.get(key, ("", "")), strict=True):
            caption = f"{symbol} ({shortcut.upper()})" if shortcut else f"{symbol} target"
            # The hand's reversed PWM mapping makes lower pulses increase logical angle.
            if servo:
                direction = -direction
            button = ttk.Button(
                jog_row, text=caption, width=9,
                command=lambda k=key, d=direction: jog(k, d),
            )
            button.bind("<ButtonPress-1>", lambda event, k=key, d=direction: mouse_press(event, k, d))
            button.bind("<Leave>", lambda _: end_hold("mouse"))
            button.pack(side="left", padx=2)
            jog_buttons[key][direction] = button
        stop_button = ttk.Button(root, text="Stop", command=lambda k=key: stop([k]))
        stop_button.grid(row=row, column=5, padx=8)
        if not enabled:
            for widget in (cb, stop_button):
                widget.state(["disabled"])
        fields[key] = selected, current, target, speed

    def fresh_servo_pwm(key):
        reading = servo_readings.get(key)
        if reading is None or time.monotonic() - reading[3] >= FEEDBACK_TIMEOUT:
            raise ValueError(f"Waiting for {SERVO_AXES[key][0]} PWM feedback (CAN 0x4A4). Run Check CAN feedback.")
        return reading

    def taught_servo_angles(key):
        return servo_angle_bounds(key, taught[key], *fresh_servo_pwm(key)[1:3])

    def servo_command(key, target, speed):
        require_motion_session()
        label = MOTOR_AXES[key][0]
        if a.live:
            if key not in a.verified:
                raise ValueError(f"{label} is not enabled for this session.")
            if not remote_ready or remote_version < POSE_PROTOCOL_VERSION:
                raise ValueError(remote_problem or "Waiting for the Orin pose controller.")
            if key in pending_stops:
                raise ValueError(f"Waiting for {label} STOP to be submitted on Orin.")
            if key in servo_jogs_pending:
                raise ValueError(f"Waiting for {label} PWM to update after jogging. Use its Stop button to clear the request.")
        if key in taught:
            check_servo_target(key, taught_servo_angles(key), target)
        data = servo_payload(key, target, speed)
        return key, data, move_timeout(SERVO_LIMITS[key][0], speed), {}

    def hand_pose_angle(key, angle):
        lower, upper = taught_servo_angles(key) if key in taught else (0.0, SERVO_LIMITS[key][0])
        lower = max(lower, servo_zero_offsets.get(key, 0))
        if lower > upper:
            raise ValueError(f"{SERVO_AXES[key][0]} zero is outside its taught range.")
        return min(upper, max(lower, angle))

    def send_hand_pose(pose):
        try:
            commands = [
                servo_command(key, hand_pose_angle(key, angle), 25.0)
                for key, angle in FINGER_POSES[pose].items()
                if not a.live or key in a.verified
            ]
            if not commands:
                raise ValueError("No fingers are enabled for this session.")
        except ValueError as exc:
            status.set(str(exc))
        else:
            submit(commands)
        update_start_button()

    def current_step_scale(key):
        _, scale, stamp = arm_steps.get(key, (0, 0, -math.inf))
        if time.monotonic() - stamp >= FEEDBACK_TIMEOUT:
            raise ValueError(f"{AXES[key][0]}: waiting for STEP counts from the updated firmware.")
        return scale

    def absolute_command(key):
        label = MOTOR_AXES[key][0]
        _, _, tgt, vel = fields[key]
        use_steps = key in AXES and step_mode.get()
        unit = "steps" if use_steps else "degrees"
        target = read_number(tgt.get(), f"a target in {unit} for {label}")
        if use_steps:
            if not target.is_integer():
                raise ValueError(f"{label} requires a whole STEP count.")
            scale = current_step_scale(key)
        speed = read_number(vel.get(), f"a speed in degrees per second for {label}")
        if key in SERVO_AXES:
            if key != "wrist" and target < 0:
                raise ValueError(f"{label} target must be zero or positive.")
            return servo_command(key, target + servo_zero_offsets.get(key, 0), speed)
        if key in active:
            raise ValueError(f"{label} is moving. Wait for its target or press Stop.")
        angle = live_angle(key) if a.live else readings.get(key, (0.0, 0))[0]
        raw_target = (
            (round(zero_offsets.get(key, 0) * scale) + axis_sign(key) * target) / scale
            if use_steps else to_can_angle(key, target, zero=zero_offsets.get(key, 0))
        )
        return arm_command(key, raw_target, speed, angle, arm_limits(key))

    def checked_commands():
        if remote_problem:
            raise ValueError(remote_problem)
        selected = [
            key for key, (sel, _, target, _) in fields.items()
            if (target.get().strip() if use_entered_targets else sel.get())
        ]
        if not selected:
            raise ValueError(
                "Enter one or more targets to send together."
                if use_entered_targets else "Tick motor rows to submit their targets together."
            )
        return [absolute_command(key) for key in selected]

    def start_axis(key):
        try:
            command = absolute_command(key)
        except ValueError as exc:
            status.set(str(exc))
        else:
            submit([command])
        update_start_button()
        return "break"

    def update_start_button():
        if home_button is not None:
            allowed = (home_supported and (not a.live or remote_ready) and homing is None
                       and motion_session_state == "disabled" and teaching_axis is None and can_zero_arm())
            home_button.state(["!disabled"] if allowed else ["disabled"])
        if reconnect_button is not None:
            reconnect_button.state(
                ["!disabled"] if remote is None and pause_token is None else ["disabled"]
            )
        if enable_motion_button is not None:
            enable_motion_button.configure(text="Disable motion" if motion_session_state == "enabled" else "Enable motion")
            enable_motion_button.state(["!disabled"] if remote_ready and motion_session_state != "enabling" and not homing else ["disabled"])
        if a.live:
            hand_state = ["!disabled"] if motion_session_state == "enabled" and remote_version >= POSE_PROTOCOL_VERSION else ["disabled"]
            for button in hand_buttons:
                button.state(hand_state)
        if zero_button is not None:
            enabled = not homing and can_zero_arm() and bool(available_offsets() or servo_readings)
            zero_button.state(["!disabled"] if enabled else ["disabled"])
        for key, buttons in jog_buttons.items():
            for direction, button in buttons.items():
                if key in SERVO_AXES:
                    enabled = servo_jog_ready(key, direction)
                else:
                    try:
                        jog_command(key, direction)
                    except ValueError:
                        enabled = False
                    else:
                        enabled = True
                if key in stream.started:
                    enabled = direction == held_jogs.get(key, (0,))[0]
                button.state(["!disabled"] if enabled else ["disabled"])
        try:
            checked_commands()
        except ValueError as exc:
            start_button.state(["disabled"])
            readiness.set(str(exc))
        else:
            start_button.state(["!disabled"])
            readiness.set("Ready to submit the entered target.")

    def start():
        try:
            commands = checked_commands()
        except ValueError as exc:
            readiness.set(str(exc))
            return
        submit(commands)
        update_start_button()

    def forget_stale_arm(key):
        if key in active:
            stop([key])
        zero_offsets.pop(key, None)
        calibration_reference.pop(key, None)
        draft_limits.pop(key, None)
        arm_steps.pop(key, None)
        held_jogs.pop(key, None)

    def show_angle(key, value):
        now = time.monotonic()
        previous = readings.get(key)
        if a.live and previous is not None and now - previous[1] > FEEDBACK_TIMEOUT:
            forget_stale_arm(key)
            message = f"{AXES[key][0]}: CAN feedback returned."
            write(message)
            status.set(message)
        readings[key] = value, now
        display = from_can_angle(key, value, zero=zero_offsets.get(key, 0))
        reference = "" if key in zero_offsets else " (boot)"
        if key == "elbow" and elbow_state in ELBOW_BLOCKED_STATES:
            reference = f" · {elbow_state}"
        elif key in arm_steps and now - arm_steps[key][2] < FEEDBACK_TIMEOUT:
            count, scale, _ = arm_steps[key]
            origin = round(zero_offsets.get(key, 0) * scale)
            reference += f" · {axis_sign(key) * (count - origin):+d} steps"
        elif key == "elbow" and elbow_steps is not None:
            reference += f" · {axis_sign(key) * elbow_steps:+d} steps from boot"
        fields[key][1].set(f"{display:.2f}°{reference}")

    def show_servo_pwm(key, pulse, lower, upper):
        pending = servo_jogs_pending.get(key)
        if pending and (pulse - pending[0]) * pending[1] > 0:
            servo_jogs_pending.pop(key)
            write(f"{SERVO_AXES[key][0]}: commanded PWM changed to {pulse} µs.")
        elif key not in servo_readings and a.live:
            write(f"{SERVO_AXES[key][0]}: PWM feedback received ({pulse} µs).")
        servo_readings[key] = (pulse, lower, upper, time.monotonic())
        angle = servo_output_angle(key, pulse, lower, upper) - servo_zero_offsets.get(key, 0)
        reference = " from zero" if key in servo_zero_offsets else " output"
        fields[key][1].set(f"{pulse} µs · {angle:.1f}°{reference}")

    def clear_remote_motion():
        nonlocal remote_ready, remote_version, elbow_state, elbow_steps, motion_session_state
        nonlocal home_supported
        home_supported = False
        if homing:
            finish_homing(None)
        motion_session_state = "disabled"
        memory_status.set("Unknown • Check the reference after reconnecting")
        elbow_state = None
        elbow_steps = None
        remote_ready = False
        remote_version = 0
        stream.supported = False
        for key in list(stream.started):
            stream.forget(key)
        readings.clear()
        zero_offsets.clear()
        servo_zero_offsets.clear()
        calibration_reference.clear()
        draft_limits.clear()
        arm_steps.clear()
        held_jogs.clear()
        pending_stops.clear()
        active.clear()
        servo_readings.clear()
        servo_jogs_pending.clear()
        expanded_pwm.set(False)
        for key in set(a.verified):
            fields[key][1].set("Timed servo" if key in SERVO_AXES else "Waiting for CAN")

    def reconnect():
        nonlocal remote, remote_problem, remote_reported_fault
        if remote is not None or pause_token is not None or closing.is_set():
            return
        clear_remote_motion()
        remote_problem = None
        remote_reported_fault = False
        status.set("Connecting to Orin...")
        try:
            remote = RemoteBench(a.host, a.channel, a.verified, password=password)
        except (OSError, ValueError) as error:
            remote_problem = "Could not connect to Orin. Use Reconnect Orin to try again."
            status.set(remote_problem)
            write(str(error))
        update_start_button()

    def apply_control_commands():
        nonlocal remote, remote_problem, pause_token
        for _ in range(8):
            try:
                command = control_commands.get_nowait()
            except Empty:
                return
            token = command.get("token")
            if not isinstance(token, str) or not token:
                continue
            if command.get("command") == "pause-can" and pause_token is None:
                pause_token = token
                remote_problem = "CAN setup in progress. Waiting to reconnect."
                status.set(remote_problem)
                clear_remote_motion()
                old_remote, remote = remote, None
                if old_remote is None or old_remote.shutdown(timeout=2.0):
                    write("Orin disconnected for CAN setup.")
                    print(CAN_PAUSED_PREFIX + token, flush=True)
                else:
                    write("Could not verify a clean Orin disconnect for CAN setup.")
                update_start_button()
            elif command.get("command") == "resume-can" and token == pause_token:
                pause_token = None
                reconnect()

    def read_remote():
        nonlocal remote_ready, remote_version, remote_reported_fault, elbow_state, elbow_steps, motion_session_state
        nonlocal home_supported
        exited = remote.process.poll() is not None
        for event in remote.drain(child_exited=exited):
            kind = event["event"]
            if kind == "ready":
                home_supported = event.get("manual_homing") is True
                remote_ready = True
                remote_version = event.get("version", 0)
                stream.supported = event.get("streaming") is True
                can_state = event.get("can_state", "ERROR-ACTIVE")
                write(f"Orin connected. CAN {can_state}.")
                if remote.memory.previous:
                    write("Joint memory found. Review the saved outputs and physical marks before enabling.")
                if can_state != "ERROR-ACTIVE":
                    status.set(f"CAN is {can_state}. Listening for feedback while CAN recovers.")
                elif a.manual_zero and remote_version >= BENCH_PROTOCOL_VERSION:
                    status.set(
                        "Confirm the arm calibration reference in Teach limits before moving taught joints."
                        if taught.keys() & AXES.keys()
                        else "Waiting for arm feedback. Set 0° when you want a pose reference."
                    )
                else:
                    status.set("Connected to Orin.")
            elif kind.startswith("home_"):
                if homing and kind == "home_complete":
                    finish_homing(event["offsets"], event)
                elif kind == "home_cancelled":
                    if homing:
                        finish_homing(None)
                    if event.get("message"):
                        status.set(event["message"])
                        write(event["message"])
                elif homing:
                    homing.observe(event)
            elif kind == "motion_session":
                motion_session_state = event["state"]
                messages = {
                    "enabling": "Waiting for the ESP32s to confirm motion enable.",
                    "enabled": "Motion enabled. The first hand enable after boot applies its configured reference pose.",
                    "disabled": "Motion disabled. Enable motion before entering new targets.",
                }
                if motion_session_state == "disabled":
                    clear_holds()
                    active.clear()
                    pending_stops.clear()
                    servo_jogs_pending.clear()
                status.set(messages[motion_session_state])
                write(messages[motion_session_state])
            elif kind == "feedback_lost":
                version, supported = remote_version, stream.supported
                clear_remote_motion()
                stream.supported = supported
                remote_ready = True
                remote_version = version
                write(event["message"])
                status.set(event["message"])
            elif kind == "angle":
                first_after_loss = event["axis"] not in readings and fields[event["axis"]][1].get() == "Waiting for CAN"
                show_angle(event["axis"], event["angle"])
                if first_after_loss:
                    message = f"{AXES[event['axis']][0]}: CAN feedback received."
                    write(message)
                    status.set(message)
            elif kind == "joint_steps":
                arm_steps[event["axis"]] = event["count"], event["steps_per_degree"], time.monotonic()
            elif kind == "elbow_state":
                previous_state = elbow_state
                elbow_state = event["state"]
                elbow_steps = event.get("steps")
                if elbow_state in ELBOW_BLOCKED_STATES:
                    if "elbow" in stream.started:
                        stop(["elbow"])
                    held_jogs.pop("elbow", None)
                    calibration_reference.pop("elbow", None)
                if elbow_state != previous_state:
                    message = f"Elbow: {elbow_state}."
                    write(message)
                    status.set(message)
            elif kind == "servo_pwm":
                show_servo_pwm(event["axis"], event["pulse"], event["lower"], event["upper"])
            elif kind == "stream_ack":
                stream.pending.pop(event["axis"], None)
            elif kind == "reached":
                complete(event["axis"], event["angle"])
            elif kind == "stopped":
                stream.forget(event["axis"])
                active.pop(event["axis"], None)
                held_jogs.pop(event["axis"], None)
                pending_stops.discard(event["axis"])
                servo_jogs_pending.pop(event["axis"], None)
                label = MOTOR_AXES[event["axis"]][0]
                reason = event["reason"]
                if event["axis"] in AXES and reason.startswith(("Movement timeout", "Feedback timeout", "Stopped with")):
                    calibration_reference.pop(event["axis"], None)
                message = f"{label}: {reason}"
                write(message)
                status.set(message if reason == "Timed servo STOP submitted"
                           else f"{message}. Check that the joint stopped.")
                if event["axis"] == "elbow" and reason == "STOP frame submitted":
                    write("Elbow STOP sent. Updated firmware accepts a fresh target after a clean stop.")
            elif kind == "fault":
                remote_reported_fault = True
                raise OSError(event["message"])
            elif kind == "error":
                if "rejected" in event:
                    for key in event["rejected"]:
                        active.pop(key, None)
                        servo_jogs_pending.pop(key, None)
                        held_jogs.pop(key, None)
                else:
                    stop(list(active))
                status.set(event["message"])
                write(event["message"])
            else:
                write(event.get("message", str(event)))
        if exited:
            raise OSError("Orin connection closed.")
        memory = remote.memory
        memory.set_calibration(zero_offsets, servo_zero_offsets, calibration_reference, taught, speed_caps)
        if not memory.error and homing:
            memory_status.set("Manual homing • Normal targets locked")
        elif (not memory.error and not memory.confirmed and motion_session_state == "disabled"
              and AXES.keys() <= calibration_reference.keys()):
            memory_status.set("Arm reference set for this panel • Normal motion disabled")
        else:
            memory_status.set(memory.error or f"{memory.status} • {memory.reason}")
        if remote_ready and remote.process.poll() is None:
            remote.heartbeat()

    def poll():
        nonlocal remote, remote_problem
        if closing.is_set():
            close()
            return
        apply_control_commands()
        if remote:
            try:
                read_remote()
                now = time.monotonic()
                for key, (_, _, _, stamp) in list(servo_readings.items()):
                    if now - stamp > FEEDBACK_TIMEOUT:
                        servo_readings.pop(key)
                        servo_zero_offsets.pop(key, None)
                        held_jogs.pop(key, None)
                        fields[key][1].set("Timed servo · PWM stale")
                        write(f"{SERVO_AXES[key][0]}: PWM feedback lost (CAN 0x4A4).")
                for key, (pulse, direction, deadline) in list(servo_jogs_pending.items()):
                    if now >= deadline:
                        held_jogs.pop(key, None)
                        servo_jogs_pending[key] = pulse, direction, math.inf
                        message = f"{SERVO_AXES[key][0]}: PWM jog unconfirmed. Use its Stop button to clear the request."
                        write(message)
                        status.set(message)
                for key, (_, current, _, _) in fields.items():
                    if key in readings and now - readings[key][1] > FEEDBACK_TIMEOUT:
                        if current.get() != "STALE":
                            _, _, _, report = AXES[key]
                            write(f"{AXES[key][0]}: no fresh CAN feedback (0x{report:03X}).")
                            current.set("STALE")
                        forget_stale_arm(key)
                expired = [key for key, deadline in active.items() if now >= deadline]
                if expired:
                    for key in expired:
                        calibration_reference.pop(key, None)
                    stop(expired)
                    write("Timed out waiting for " + ", ".join(MOTOR_AXES[key][0] for key in expired))
            except Exception as exc:
                write(f"RX error: {exc}")
                motion_pending = bool(active or pending_stops)
                remote.shutdown()
                remote = None
                clear_remote_motion()
                if remote_reported_fault:
                    status.set(f"Orin responded: {exc}")
                    remote_problem = "Check CAN feedback, then use Reconnect Orin."
                else:
                    status.set(str(exc))
                    remote_problem = "Use Reconnect Orin after checking CAN status."
                if motion_pending:
                    remote_problem = "Verify that the arm stopped. Use the physical cutoff if needed."
        now = time.monotonic()
        for key, (direction, trigger, next_at) in list(held_jogs.items()):
            if key in stream.started:
                smooth_jog(key, direction, now)
            elif key not in active and now >= next_at:
                held_jogs[key] = direction, trigger, now + 0.25
                jog(key, direction)
        update_start_button()
        root.after(35 if homing or stream.started else 100, poll)

    def enable_checked(connection):
        if not homing and remote is connection and remote_ready and motion_session_state == "disabled":
            try:
                remote.send("enable_motion", reference_confirmed=True)
            except OSError as error:
                status.set(str(error))

    def toggle_motion():
        if remote is None or not remote_ready:
            return
        try:
            if motion_session_state == "enabled":
                clear_holds()
                remote.send("disable_motion")
            elif motion_session_state == "disabled":
                ask_reference(root, remote, enable_checked)
        except OSError as error:
            status.set(str(error))

    def stop_all():
        if homing:
            homing.cancel()
            return
        stop(a.verified if a.live else MOTOR_AXES)
        if remote is not None and motion_session_state == "enabled":
            try:
                remote.send("disable_motion")
            except OSError as error:
                status.set(str(error))

    def finish_homing(offsets, event=None):
        nonlocal homing
        dialog, homing = homing, None
        dialog.win.destroy()
        if dialog.started:
            for key in AXES:
                zero_offsets.pop(key, None)
                calibration_reference.pop(key, None)
                draft_limits.pop(key, None)
        message = "Homing cancelled. No new reference confirmed."
        if offsets is not None:
            try:
                values = checked_offsets(offsets, readings, time.monotonic()) if a.live else offsets
            except ValueError as exc:
                message = str(exc)
            else:
                zero_offsets.update(values)
                calibration_reference.update(values)
                message = "Arm reference confirmed. "
                if a.live:
                    count = len(AXES.keys() & taught.keys())
                    message += f"Saved limits loaded for {count}/4 arm joints. "
                    if count < len(AXES):
                        message += "Use Teach limits for missing ranges. "
                    try:
                        save_home(a.host, a.channel, event, dialog.limits)
                    except (OSError, ValueError) as exc:
                        message += f"Mug playback blocked: {exc}"
                    else:
                        message += "Mug reference saved. Close Motor controls without enabling for mug playback."
                    message += " Motion disabled. Check the hand before Enable motion."
                else:
                    message += "Preview only."
        for key in AXES:
            if key in readings:
                raw, _ = readings[key]
                fields[key][1].set(f"{from_can_angle(key, raw, zero=zero_offsets.get(key, 0)):.2f}°"
                                   + ("" if key in zero_offsets else " (boot)"))
        status.set(message)
        write(message)
        update_start_button()

    def open_homing():
        nonlocal homing
        if (homing or not home_supported or teaching_axis is not None or not can_zero_arm()
                or motion_session_state != "disabled" or root.children.get("check_reference")
                or (a.live and (not remote_ready or not remote or remote.memory.confirmed))):
            status.set("Close other dialogs and disable normal motion before manual homing.")
            return
        try:
            limits = {key: arm_limits(key) for key in AXES}
            if a.live:
                for key in AXES:
                    live_angle(key)
                    current_step_scale(key)
            else:
                for key in AXES:
                    readings.setdefault(key, (0., time.monotonic()))
        except ValueError as exc:
            status.set(str(exc))
            return
        clear_holds()
        for row in fields.values():
            row[2].set("")
        homing = HomingPanel(root, remote, limits, readings, taught, finish_homing)
        update_start_button()

    if a.live:
        enable_motion_button = ttk.Button(header, text="Enable motion", command=toggle_motion)
        enable_motion_button.pack(side="right", padx=(12, 0))
        reconnect_button = ttk.Button(header, text="Reconnect Orin", command=reconnect)
        reconnect_button.pack(side="right", padx=(12, 0))
    if a.manual_zero:
        zero_button = ttk.Button(header, text="Set current pose as 0°", command=zero_pose)
        zero_button.pack(side="right", padx=(12, 0))
    if not a.live or (a.manual_zero and AXES.keys() <= set(a.verified)):
        home_button = ttk.Button(header, text="Manual homing…", command=open_homing)
        home_button.pack(side="left", padx=12)
    start_button = ttk.Button(
        root, text="SEND ENTERED TARGETS" if use_entered_targets else "START SELECTED", command=start
    )
    controls_row = 2 + len(MOTOR_AXES)
    start_button.grid(row=controls_row, column=0, columnspan=3, sticky="ew", padx=8, pady=8)
    ttk.Button(root, text="STOP ALL", command=stop_all).grid(
        row=controls_row, column=3, columnspan=3, sticky="ew", padx=8, pady=8
    )
    options = ttk.Frame(root)
    options.grid(row=controls_row + 1, column=0, columnspan=6, sticky="ew", padx=8)
    for pose, caption in (("open", "Open hand"), ("close", "Close hand")):
        button = ttk.Button(options, text=caption, command=lambda pose=pose: send_hand_pose(pose))
        button.pack(side="left", padx=(0, 6))
        hand_buttons.append(button)
    ttk.Label(options, text="Arm travel ±° from boot").pack(side="left", padx=(12, 4))
    ttk.Entry(options, textvariable=travel_setting, width=5).pack(side="left")
    ttk.Label(options, text="(elbow ≤90°, shoulders ≤60°)").pack(side="left", padx=(4, 0))
    ttk.Label(options, text="Speed cap °/s").pack(side="left", padx=(12, 4))
    ttk.Entry(options, textvariable=speed_setting, width=5).pack(side="left")

    def toggle_calibration():
        clear_holds()
        if expanded_pwm.get() and a.live and not messagebox.askyesno(
            "Cable calibration",
            "Enable PWM jog across 500–2500 µs? Release cable tension first and find each endpoint in small steps.",
            parent=root,
        ):
            expanded_pwm.set(False)
        status.set("PWM calibration range: 500–2500 µs." if expanded_pwm.get()
                   else "PWM jog uses the controller limits for each servo.")
        update_start_button()

    def toggle_step_mode():
        if step_mode.get():
            continuous.set(False)
        target_heading.set("Target (arm steps / servo °)" if step_mode.get() else "Target (deg)")
        clear_holds()
        for key in AXES:
            fields[key][2].set("")
        update_start_button()

    units = ttk.Frame(root)
    units.grid(row=controls_row + 2, column=0, columnspan=6, sticky="ew", padx=8, pady=4)
    ttk.Button(units, text="Joint memory…", command=lambda: memory_window(
        root, remote.memory if remote else None
    )).pack(side="right", padx=4)
    if a.live:
        def edit_speed_caps():
            clear_holds()
            dialog = tk.Toplevel(root)
            dialog.title("Manual speed caps")
            ttk.Label(dialog, text="The lower of the global and joint caps applies (°/s).").grid(
                row=0, columnspan=2, padx=14, pady=10)
            values = {}
            for row, key in enumerate(AXES, 1):
                ttk.Label(dialog, text=AXES[key][0]).grid(row=row, column=0, sticky="w", padx=14)
                values[key] = tk.StringVar(value=f"{speed_caps[key]:g}")
                ttk.Entry(dialog, width=8, textvariable=values[key]).grid(row=row, column=1, pady=3)
            note = tk.StringVar(value="Set caps before homing to use them for mug playback.")
            ttk.Label(dialog, textvariable=note).grid(row=5, columnspan=2, pady=8)

            def apply():
                if active or held_jogs or pending_stops:
                    note.set("Wait until all joints are stationary.")
                    return
                try:
                    speed_caps.update({k: joint_limits(k, 1, read_number(v.get(), "a cap"))[1]
                                       for k, v in values.items()})
                except ValueError as exc:
                    note.set(str(exc))
                    return
                dialog.destroy()
                update_start_button()

            ttk.Button(dialog, text="Apply", command=apply).grid(row=6, columnspan=2, pady=8)

        ttk.Button(units, text="Joint caps…", command=edit_speed_caps).pack(side="right")
        ttk.Label(root, textvariable=memory_status, wraplength=800).grid(
            row=controls_row + 8, column=0, columnspan=6, pady=(0, 5))

        def toggle_continuous():
            if continuous.get() and step_mode.get():
                step_mode.set(False)
                toggle_step_mode()
            else:
                clear_holds()

        ttk.Checkbutton(units, text="Continuous arm jog (hold to move)", variable=continuous,
                        command=toggle_continuous).pack(side="left", padx=8)
        ttk.Checkbutton(units, text="Arm targets in steps", variable=step_mode,
                        command=toggle_step_mode).pack(side="left")
        ttk.Label(units, text="Arm jog steps").pack(side="left", padx=(12, 4))
        ttk.Entry(units, textvariable=step_jog, width=6).pack(side="left")

    def open_teaching():
        nonlocal teaching_axis
        if teaching_axis is not None:
            return
        clear_holds()
        axes = {MOTOR_AXES[key][0]: key for key in MOTOR_AXES if key in a.verified}
        panel = ttk.LabelFrame(root, text="Teach limits", padding=8)
        panel.grid(row=controls_row + 3, column=0, columnspan=6, sticky="ew", padx=8, pady=4)
        choice = tk.StringVar(value=next(iter(axes)))
        teaching_axis = axes[choice.get()]
        draft = draft_limits
        summary = tk.StringVar()
        row = ttk.Frame(panel)
        row.pack(fill="x")
        selector = ttk.Combobox(row, textvariable=choice, values=tuple(axes), state="readonly", width=22)
        selector.pack(side="left", padx=(0, 6))
        manual_row = ttk.Frame(panel)
        manual_row.pack(fill="x", pady=(4, 0))
        manual_min = tk.StringVar()
        manual_max = tk.StringVar()
        for caption, value in (("Min °", manual_min), ("Max °", manual_max)):
            ttk.Label(manual_row, text=caption).pack(side="left", padx=(4, 2))
            ttk.Entry(manual_row, textvariable=value, width=8).pack(side="left")
        ttk.Label(panel, text="Jog the selected axis. Min is toward − and Max is toward +. Leave clearance at both ends.").pack(anchor="w", pady=(4, 0))

        def display():
            key = axes[choice.get()]
            unit = "° from reference" if key in AXES else " µs PWM"
            saved = taught.get(key)
            points = draft.get(key, {})
            if saved:
                minimum, maximum = saved if key in AXES else saved[::-1]
                text = f"Saved min {minimum:g} and max {maximum:g}{unit}."
            else:
                text = "No saved range."
            if points:
                text += " Captured " + ", ".join(f"{name} {value:g}{unit}" for name, value in points.items()) + "."
            summary.set(text)
            if saved is not None and key in AXES:
                manual_min.set(f"{saved[0]:g}")
                manual_max.set(f"{saved[1]:g}")
            elif saved is not None and key in servo_zero_offsets:
                try:
                    lower, upper = taught_servo_angles(key)
                except ValueError:
                    return
                zero = servo_zero_offsets[key]
                manual_min.set(f"{lower - zero:.2f}")
                manual_max.set(f"{upper - zero:.2f}")

        def select(_event):
            nonlocal teaching_axis
            clear_holds()
            teaching_axis = axes[choice.get()]
            expanded_pwm.set(False)
            manual_min.set("")
            manual_max.set("")
            display()
            update_start_button()

        def confirm_reference():
            if active or pending_stops:
                summary.set("Wait until the arm is stationary.")
                return
            offsets = available_offsets()
            if not offsets:
                summary.set("Waiting for fresh arm feedback.")
                return
            if not messagebox.askyesno(
                "Confirm calibration reference",
                "Is the supported arm stationary in the same physical reference pose used to teach its limits?",
                parent=root,
            ):
                return
            calibration_reference.update(offsets)
            for key in offsets:
                draft.pop(key, None)
            summary.set("Reference confirmed for " + ", ".join(AXES[key][0] for key in offsets) + ".")

        def capture(name):
            key = axes[choice.get()]
            try:
                if key in active or key in pending_stops or key in held_jogs or key in servo_jogs_pending:
                    raise ValueError("Release jog and wait for the axis to stop.")
                if key in AXES:
                    value = round(from_can_angle(key, live_angle(key), zero=calibrated_arm_reference(key)), 4)
                    check_operator_arm_target(key, value)
                else:
                    reading = servo_readings.get(key)
                    if reading is None or time.monotonic() - reading[3] >= FEEDBACK_TIMEOUT:
                        raise ValueError("Waiting for fresh servo PWM.")
                    value = reading[0]
                points = draft.setdefault(key, {})
                points[name] = value
                saved = taught.get(key)
                if saved:
                    minimum, maximum = saved if key in AXES else saved[::-1]
                    points.setdefault("min", minimum)
                    points.setdefault("max", maximum)
                if points.keys() == {"min", "max"}:
                    bounds = (points["min"], points["max"]) if key in AXES else (points["max"], points["min"])
                    taught[key] = save_range(a.host, a.channel, key, *bounds)
                    draft.pop(key)
                    write(f"{MOTOR_AXES[key][0]} taught limits saved.")
                display()
            except (ValueError, OSError) as exc:
                summary.set(str(exc))

        def save_numeric_limits():
            key = axes[choice.get()]
            try:
                if key in active or key in pending_stops or key in held_jogs or key in servo_jogs_pending:
                    raise ValueError("Wait until the selected joint is stationary.")
                minimum = read_number(manual_min.get(), "a minimum angle")
                maximum = read_number(manual_max.get(), "a maximum angle")
                if not minimum < maximum or not minimum <= 0 <= maximum:
                    raise ValueError("Enter min < max with 0° inside the range.")
                if key in AXES:
                    reference = calibrated_arm_reference(key)
                    for endpoint in (minimum, maximum):
                        check_operator_arm_target(key, endpoint)
                        if abs(to_can_angle(key, endpoint, zero=reference)) > MAX_TRAVEL_DEG[key]:
                            raise ValueError(f"{AXES[key][0]} limits exceed its ±{MAX_TRAVEL_DEG[key]:g}° boot travel cap.")
                    bounds = minimum, maximum
                else:
                    if key not in servo_zero_offsets:
                        raise ValueError("Set the current pose as 0° before entering servo limits.")
                    if key != "wrist" and minimum < 0:
                        raise ValueError("Finger limits start at 0° or above.")
                    _, low, high, _ = fresh_servo_pwm(key)
                    zero = servo_zero_offsets[key]
                    maximum_angle = SERVO_LIMITS[key][0]
                    if not 0 <= zero + minimum < zero + maximum <= maximum_angle:
                        raise ValueError("These endpoints are outside the servo’s configured output range.")
                    bounds = (pwm_from_angle(key, zero + maximum, low, high),
                              pwm_from_angle(key, zero + minimum, low, high))
                taught[key] = save_range(a.host, a.channel, key, *bounds)
                draft.pop(key, None)
                display()
                write(f"{MOTOR_AXES[key][0]} limits saved.")
            except (ValueError, OSError) as exc:
                summary.set(str(exc))
            update_start_button()

        def close_teaching():
            nonlocal teaching_axis
            clear_holds()
            teaching_axis = None
            expanded_pwm.set(False)
            panel.destroy()
            update_start_button()

        selector.bind("<<ComboboxSelected>>", select)
        ttk.Button(manual_row, text="Save entered limits", command=save_numeric_limits).pack(side="left", padx=6)
        for endpoint in ("min", "max"):
            ttk.Button(row, text=f"Set {endpoint}", command=lambda name=endpoint: capture(name)).pack(side="left", padx=2)
        ttk.Button(row, text="Confirm arm reference", command=confirm_reference).pack(side="left", padx=4)
        ttk.Checkbutton(panel, text="Use extended PWM range", variable=expanded_pwm,
                        command=toggle_calibration).pack(anchor="w")
        ttk.Label(panel, textvariable=summary, wraplength=680).pack(anchor="w")
        ttk.Button(row, text="Done", command=close_teaching).pack(side="right")
        display()
        update_start_button()

    if a.live:
        ttk.Button(options, text="Teach limits…", command=open_teaching).pack(side="left", padx=(12, 0))

    ttk.Label(root, textvariable=status, wraplength=680).grid(
        row=controls_row + 4, column=0, columnspan=6, pady=6
    )
    ttk.Label(root, textvariable=readiness, wraplength=600).grid(
        row=controls_row + 5, column=0, columnspan=6, pady=(0, 6)
    )
    root.rowconfigure(controls_row + 7, weight=1)
    log_panel.grid(row=controls_row + 7, column=0, columnspan=6, sticky="nsew", padx=8, pady=8)
    ttk.Label(
        root, text="Enter sends the current row. Precision finishes one step. Continuous jog stops on release. Esc stops all."
    ).grid(row=controls_row + 6, column=0, columnspan=6, pady=(0, 4))

    pressed_keys = set()

    def on_key_press(event):
        if homing:
            if event.keysym == "Escape":
                homing.cancel()
            return "break"
        if event.keysym == "Escape":
            stop(a.verified if a.live else MOTOR_AXES)
            return "break"
        if isinstance(event.widget, (tk.Entry, ttk.Entry)):
            return None
        shortcut = event.keysym if len(event.keysym) > 1 else event.keysym.lower()
        for key, shortcuts in JOG_KEYS.items():
            if shortcut in shortcuts:
                if shortcut not in pressed_keys:
                    pressed_keys.add(shortcut)
                    begin_hold(key, (-1, 1)[shortcuts.index(shortcut)], shortcut)
                return "break"
        return None

    def on_key_release(event):
        key = event.keysym if len(event.keysym) > 1 else event.keysym.lower()
        pressed_keys.discard(key)
        end_hold(key)

    root.bind("<KeyPress>", on_key_press)
    root.bind("<KeyRelease>", on_key_release)
    def clear_holds():
        if stream.started:
            stop(list(stream.started))
        pressed_keys.clear()
        held_jogs.clear()

    root.bind("<ButtonRelease-1>", lambda _: end_hold("mouse"))
    root.bind("<FocusOut>", lambda _: root.after_idle(
        lambda: clear_holds() if root.focus_displayof() is None else None))
    def limits_changed(*_):
        clear_holds()
        update_start_button()

    for setting in (travel_setting, speed_setting):
        setting.trace_add("write", limits_changed)
    for selected, _, target, speed in fields.values():
        for variable in (selected, target, speed):
            variable.trace_add("write", lambda *_: update_start_button())
    update_start_button()

    def close():
        if homing:
            homing.cancel()
        if remote:
            remote.shutdown()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    if a.live:
        root.after_idle(reconnect)
    root.after_idle(root.focus_force)
    root.after(100, poll)
    root.mainloop()


if __name__ == "__main__":
    main()
