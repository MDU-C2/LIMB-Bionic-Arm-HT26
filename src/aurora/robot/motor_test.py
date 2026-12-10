# Christian och Majd
"""LIMB manual CAN panel for the desktop, with demo and verified bench modes."""

import argparse
import math
import struct
import sys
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
    FEEDBACK_TIMEOUT,
    FINGER_POSES,
    MAX_ABS_TARGET_DEG,
    MAX_TRAVEL_DEG,
    MOTOR_AXES,
    POSE_PROTOCOL_VERSION,
    SERVO_AXES,
    SERVO_LIMITS,
    BenchMotion,
    jog_target,
    joint_limits,
    move_timeout,
    payload,
    servo_payload,
)
from aurora.robot.orin_connection import RemoteBench
from aurora.robot.ssh_password import read_password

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
    p.add_argument("--live", action="store_true")
    p.add_argument("--channel", default="can0")
    p.add_argument("--host", default="")
    p.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--verified", nargs="+", choices=tuple(MOTOR_AXES), default=[])
    p.add_argument("--feedback", choices=("measured", "estimated"), default="estimated")
    p.add_argument("--manual-zero", action="store_true", help="Use a manually chosen estimated zero")
    a = p.parse_args()
    if a.live and not a.host and not sys.platform.startswith("linux"):
        p.error("Enter the Orin SSH host to use live mode from this computer.")
    if a.live and not a.verified:
        p.error("Live mode requires --verified with bench-validated axes.")
    if a.live and set(a.verified) & SERVO_AXES.keys() and not a.host:
        p.error("Use an Orin SSH host for timed servo control.")
    if a.manual_zero and (not a.live or a.feedback != "estimated"):
        p.error("--manual-zero requires estimated live feedback.")
    if a.password_stdin and not (a.live and a.host):
        p.error("A password requires a live connection to Orin.")
    root = tk.Tk()
    root.title("AURORA | Motor controls")
    root.resizable(False, True)
    bus = None
    can = None
    remote = None
    remote_mode = bool(a.live and a.host)
    password = None
    if a.live:
        if not a.manual_zero and not messagebox.askyesno(
            "Bench safety",
            "Confirm isolated test bench, matching bench firmware, unloaded joints, independent power cutoff, the selected feedback profile active and no person attached to the robot.\n\nProceed with live CAN?",
        ):
            root.destroy()
            return
        try:
            if remote_mode:
                password = read_password() if a.password_stdin else None
            else:
                import can

                bus = can.Bus(interface="socketcan", channel=a.channel, bitrate=1_000_000)
        except Exception as exc:
            messagebox.showerror("CAN unavailable", str(exc), parent=root)
            root.destroy()
            return
    use_entered_targets = a.manual_zero or not a.live
    zero_offsets = {}
    pending_stops = set()
    travel_setting = tk.StringVar(value=f"{MAX_ABS_TARGET_DEG:g}")
    speed_setting = tk.StringVar(value=f"{DEFAULT_JOINT_SPEED_DPS:g}")
    header = ttk.Frame(root)
    header.grid(row=0, column=0, columnspan=6, sticky="ew", padx=8, pady=10)
    title = "Live motor controls" if a.live else "Motor controls preview"
    ttk.Label(
        header,
        text=title,
        font=("TkDefaultFont", 13, "bold"),
    ).pack(side="left")
    zero_button = None
    for col, title in enumerate(
        ("Motor", f"{a.feedback.title()} (deg)", "Target (deg)", "Speed (deg/s)", "Jog 1°", "Stop")
    ):
        ttk.Label(root, text=title).grid(row=1, column=col, padx=8)
    fields, readings = {}, {}
    status = tk.StringVar(
        value=(
            "Connecting to Orin..."
            if remote_mode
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
    local_motion = {}
    jog_buttons = {}
    hand_buttons = []
    remote_ready = False
    remote_version = 0
    remote_reported_fault = False
    remote_problem = None
    pause_token = None
    reconnect_button = None
    closing = Event()
    held_jogs = {}
    control_commands = SimpleQueue()
    enable_ctrl_break_as_interrupt(
        stdin_stop=True, on_stop=closing.set,
        on_command=control_commands.put if remote_mode else None,
    )

    def write(s):
        print(s, flush=True)
        follow_tail = log.yview()[1] >= 0.999
        log.configure(state="normal")
        log.insert("end", s + "\n")
        if follow_tail:
            log.see("end")
        log.configure(state="disabled")

    def send(key, data, **limits):
        ident = MOTOR_AXES[key][1 if data else 2]
        if remote:
            if data:
                target, speed = struct.unpack("<ff", data)
                remote.send("move", axis=key, target=target, speed=speed, **limits)
            else:
                remote.send("stop", axis=key)
        elif bus is not None:
            bus.send(
                can.Message(arbitration_id=ident, data=data, is_extended_id=False), timeout=0.1
            )
        label = MOTOR_AXES[key][0]
        if data:
            target, speed = struct.unpack("<ff", data)
            write(f"{label}: requested {target:.2f}° at {speed:g}°/s (CAN 0x{ident:03X}).")
        else:
            write(f"{label}: STOP requested (CAN 0x{ident:03X}).")

    def stop(keys):
        if remote_mode and not remote_ready:
            return
        requested = False
        failed = []
        for key in keys:
            held_jogs.pop(key, None)
            if a.live and key not in a.verified:
                continue
            if a.manual_zero and key in AXES and key not in zero_offsets and key not in active:
                continue
            requested = True
            try:
                send(key, b"")
                if a.manual_zero and remote:
                    pending_stops.add(key)
                active.pop(key, None)
                local_motion.pop(key, None)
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
        if remote_mode and not remote_ready:
            raise ValueError(remote_problem or "Connecting to Orin.")
        if a.manual_zero and remote and remote_version < BENCH_PROTOCOL_VERSION:
            raise ValueError("Update the offline Orin kit to enable motion.")
        angle = fresh_angle(key)
        if a.manual_zero and abs(angle) > MAX_TRAVEL_DEG[key] + 0.01:
            raise ValueError(f"{label} is outside the ESP32 bench range.")
        return angle

    def live_angle(key):
        angle = available_angle(key)
        if a.manual_zero and key not in zero_offsets:
            raise ValueError(f"Set the current pose as 0° for {AXES[key][0]}.")
        if key in pending_stops:
            raise ValueError(f"Waiting for {AXES[key][0]} STOP to be submitted on Orin.")
        return angle

    def can_zero_arm():
        return not (active.keys() & AXES.keys() or pending_stops & AXES.keys())

    def zero_pose():
        if not can_zero_arm():
            return
        offsets = available_offsets()
        if offsets:
            zero_offsets.clear()
            zero_offsets.update(offsets)
            for key in AXES:
                _, current, target, _ = fields[key]
                target.set("")
                if key in offsets:
                    current.set("0.00")
            status.set("Current pose set to 0° for " + ", ".join(AXES[key][0] for key in offsets))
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
        local_motion.pop(key, None)
        relative = angle - zero_offsets.get(key, 0)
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
        return {"travel": travel, "speed_limit": speed_limit}

    def arm_command(key, target, speed, angle, limits):
        data = payload(target, speed, **limits)
        timeout = move_timeout(abs(target - angle), speed)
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
                    now = time.monotonic()
                    active[key] = now + timeout + (0.5 if remote else 0)
                    if bus is not None:
                        local_motion[key] = BenchMotion(fresh_angle(key), target, now, timeout)
                if grouped:
                    pose.append({"axis": key, "target": target, "speed": speed, **limits})
                else:
                    send(key, data, **limits)
                if use_entered_targets:
                    fields[key][2].set("")
                if not a.live:
                    if key in AXES:
                        show_angle(key, target)
                    else:
                        fields[key][1].set(f"{target:.2f} (preview)")
            if grouped:
                remote.send("pose", targets=pose)
                for key, data, _, _ in commands:
                    label, ident, _, _ = MOTOR_AXES[key]
                    target, speed = struct.unpack("<ff", data)
                    write(f"{label}: submitted {target:.2f}° at {speed:g}°/s (CAN 0x{ident:03X}).")
        except Exception as exc:
            write(f"TX failed: {exc}")
            stop(list(active))
            return
        status.set("Movement requested." if a.live else "Preview updated.")

    def jog_command(key, direction):
        if key in active:
            raise ValueError(f"{AXES[key][0]} is moving. Wait for its target or press Stop.")
        angle = live_angle(key) if a.live else readings.get(key, (0.0, 0))[0]
        if remote and remote_version < BENCH_PROTOCOL_VERSION:
            raise ValueError("Update the offline Orin kit to enable jog controls.")
        limits = arm_limits(key)
        requested_speed = read_number(fields[key][3].get(), f"a speed for {AXES[key][0]}")
        return arm_command(
            key, jog_target(angle, direction, limits["travel"]), requested_speed, angle, limits
        )

    def jog(key, direction):
        try:
            command = jog_command(key, direction)
        except ValueError as exc:
            held_jogs.pop(key, None)
            status.set(str(exc))
        else:
            submit([command])
        update_start_button()

    def begin_hold(key, direction, trigger):
        if key in active:
            return
        held_jogs[key] = direction, trigger, time.monotonic() + 0.25
        jog(key, direction)

    def end_hold(trigger):
        for key, (_, source, _) in list(held_jogs.items()):
            if source == trigger:
                del held_jogs[key]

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
            "Timed servo" if servo else
            "Waiting for CAN" if a.manual_zero else "--" if a.live else "0.0 (demo)"
        )
        target = tk.StringVar()
        speed = tk.StringVar(value="25.0" if servo else "1.0")
        cb = (
            ttk.Label(root, text=label)
            if use_entered_targets else ttk.Checkbutton(root, text=label, variable=selected)
        )
        cb.grid(row=row, column=0, sticky="w", padx=8, pady=2)
        ttk.Label(root, textvariable=current).grid(row=row, column=1)
        entry_state = "normal" if enabled else "disabled"
        target_entry = tk.Entry(
            root,
            textvariable=target,
            width=12,
            state=entry_state,
            takefocus=enabled,
            highlightthickness=1,
            highlightbackground="#aeb8c6",
            highlightcolor="#2760aa",
        )
        speed_entry = tk.Entry(
            root,
            textvariable=speed,
            width=12,
            state=entry_state,
            takefocus=enabled,
            highlightthickness=1,
            highlightbackground="#aeb8c6",
            highlightcolor="#2760aa",
        )
        jog_row = ttk.Frame(root)
        jog_row.grid(row=row, column=4, padx=8)
        jog_buttons[key] = {}
        for direction, symbol, shortcut in zip((-1, 1), ("−", "+"), JOG_KEYS.get(key, ()), strict=False):
            button = ttk.Button(
                jog_row, text=f"{symbol} ({shortcut.upper()})", width=9,
                command=lambda k=key, d=direction: jog(k, d),
            )
            button.bind("<ButtonPress-1>", lambda event, k=key, d=direction: mouse_press(event, k, d))
            button.bind("<Leave>", lambda _: end_hold("mouse"))
            button.pack(side="left", padx=2)
            jog_buttons[key][direction] = button
        stop_button = ttk.Button(root, text="Stop", command=lambda k=key: stop([k]))
        target_entry.grid(row=row, column=2, padx=8)
        speed_entry.grid(row=row, column=3, padx=8)
        stop_button.grid(row=row, column=5, padx=8)
        if enabled:
            target_entry.bind("<Button-1>", lambda event: event.widget.focus_set())
            speed_entry.bind("<Button-1>", lambda event: event.widget.focus_set())
            for entry in (target_entry, speed_entry):
                entry.bind("<Return>", lambda _, k=key: start_axis(k))
                entry.bind("<KP_Enter>", lambda _, k=key: start_axis(k))
        else:
            for widget in (cb, stop_button):
                widget.state(["disabled"])
        fields[key] = selected, current, target, speed

    def servo_command(key, target, speed):
        label = MOTOR_AXES[key][0]
        if a.live:
            if key not in a.verified:
                raise ValueError(f"{label} is not enabled for this session.")
            if not remote_ready or remote_version < POSE_PROTOCOL_VERSION:
                raise ValueError(remote_problem or "Waiting for the Orin pose controller.")
            if key in pending_stops:
                raise ValueError(f"Waiting for {label} STOP to be submitted on Orin.")
        data = servo_payload(key, target, speed)
        return key, data, move_timeout(SERVO_LIMITS[key][0], speed), {}

    def send_hand_pose(pose):
        try:
            commands = [
                servo_command(key, angle, 25.0)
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

    def absolute_command(key):
        label = MOTOR_AXES[key][0]
        _, _, tgt, vel = fields[key]
        target = read_number(tgt.get(), f"a target in degrees for {label}")
        speed = read_number(vel.get(), f"a speed in degrees per second for {label}")
        if key in SERVO_AXES:
            return servo_command(key, target, speed)
        if key in active:
            raise ValueError(f"{label} is moving. Wait for its target or press Stop.")
        angle = live_angle(key) if a.live else readings.get(key, (0.0, 0))[0]
        return arm_command(key, target + zero_offsets.get(key, 0), speed, angle, arm_limits(key))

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
        if reconnect_button is not None:
            reconnect_button.state(
                ["!disabled"] if remote is None and pause_token is None else ["disabled"]
            )
        if remote_mode:
            hand_state = ["!disabled"] if remote_ready and remote_version >= POSE_PROTOCOL_VERSION else ["disabled"]
            for button in hand_buttons:
                button.state(hand_state)
        if zero_button is not None:
            enabled = can_zero_arm() and bool(available_offsets())
            zero_button.state(["!disabled"] if enabled else ["disabled"])
        for key, buttons in jog_buttons.items():
            for direction, button in buttons.items():
                try:
                    jog_command(key, direction)
                except ValueError:
                    button.state(["disabled"])
                else:
                    button.state(["!disabled"])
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

    def show_angle(key, value):
        now = time.monotonic()
        previous = readings.get(key)
        if previous is not None and now - previous[1] > FEEDBACK_TIMEOUT:
            if key in active:
                stop([key])
            zero_offsets.pop(key, None)
            held_jogs.pop(key, None)
            message = f"{AXES[key][0]}: CAN feedback returned."
            write(message)
            status.set(f"{message} Set the current pose as 0°." if a.manual_zero else message)
        readings[key] = value, now
        if a.manual_zero and key not in zero_offsets:
            fields[key][1].set("Ready to zero")
        else:
            fields[key][1].set(f"{value - zero_offsets.get(key, 0):.2f}")
        motion = local_motion.get(key)
        if motion is not None and motion.reached(value, now):
            complete(key, value)

    def clear_remote_motion():
        nonlocal remote_ready, remote_version
        remote_ready = False
        remote_version = 0
        readings.clear()
        zero_offsets.clear()
        held_jogs.clear()
        pending_stops.clear()
        active.clear()
        local_motion.clear()
        for key in AXES.keys() & set(a.verified):
            fields[key][1].set("Waiting for CAN")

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
        nonlocal remote_ready, remote_version, remote_reported_fault
        exited = remote.process.poll() is not None
        for event in remote.drain(child_exited=exited):
            kind = event["event"]
            if kind == "ready":
                remote_ready = True
                remote_version = event.get("version", 0)
                can_state = event.get("can_state", "ERROR-ACTIVE")
                write(f"Orin connected. CAN {can_state}.")
                if can_state != "ERROR-ACTIVE":
                    status.set(f"CAN is {can_state}. Listening for feedback while CAN recovers.")
                elif a.manual_zero and remote_version >= BENCH_PROTOCOL_VERSION:
                    status.set("Support the stationary arm and set its current pose as 0°.")
                else:
                    status.set("Connected to Orin.")
            elif kind == "feedback_lost":
                readings.clear()
                zero_offsets.clear()
                held_jogs.clear()
                for key in AXES.keys() & set(a.verified):
                    fields[key][1].set("Waiting for CAN")
                write(event["message"])
                status.set(event["message"])
            elif kind == "angle":
                first_after_loss = event["axis"] not in readings and fields[event["axis"]][1].get() == "Waiting for CAN"
                show_angle(event["axis"], event["angle"])
                if first_after_loss:
                    message = f"{AXES[event['axis']][0]}: CAN feedback received."
                    write(message)
                    status.set(f"{message} Set the current pose as 0°." if a.manual_zero else message)
            elif kind == "reached":
                complete(event["axis"], event["angle"])
            elif kind == "stopped":
                active.pop(event["axis"], None)
                held_jogs.pop(event["axis"], None)
                pending_stops.discard(event["axis"])
                label = MOTOR_AXES[event["axis"]][0]
                message = f"{label}: {event['reason']}"
                write(message)
                status.set(message if event["reason"] == "Timed servo STOP submitted"
                           else f"{message}. Check that the joint stopped.")
            elif kind == "fault":
                remote_reported_fault = True
                raise OSError(event["message"])
            elif kind == "error":
                if "rejected" in event:
                    for key in event["rejected"]:
                        active.pop(key, None)
                        held_jogs.pop(key, None)
                else:
                    stop(list(active))
                status.set(event["message"])
                write(event["message"])
            else:
                write(event.get("message", str(event)))
        if exited:
            raise OSError("Orin connection closed.")
        if remote_ready and remote.process.poll() is None:
            remote.heartbeat()

    def poll():
        nonlocal remote, remote_problem
        if closing.is_set():
            close()
            return
        apply_control_commands()
        if remote or bus:
            try:
                if remote:
                    read_remote()
                else:
                    for _ in range(100):
                        msg = bus.recv(timeout=0)
                        if msg is None:
                            break
                        if (
                            msg.is_extended_id
                            or msg.is_remote_frame
                            or msg.is_error_frame
                            or len(msg.data) != 4
                        ):
                            continue
                        for key, (_, _, _, report) in AXES.items():
                            if msg.arbitration_id == report:
                                (value,) = struct.unpack("<f", msg.data)
                                if math.isfinite(value):
                                    show_angle(key, value)
                now = time.monotonic()
                for key, (_, current, _, _) in fields.items():
                    if key in readings and now - readings[key][1] > FEEDBACK_TIMEOUT:
                        if current.get() != "STALE":
                            _, _, _, report = AXES[key]
                            write(f"{AXES[key][0]}: no fresh CAN feedback (0x{report:03X}).")
                            current.set("STALE")
                        if key in active:
                            stop([key])
                        zero_offsets.pop(key, None)
                        held_jogs.pop(key, None)
                expired = [key for key, deadline in active.items() if now >= deadline]
                if expired:
                    stop(expired)
                    write("Timed out waiting for " + ", ".join(MOTOR_AXES[key][0] for key in expired))
            except Exception as exc:
                write(f"RX error: {exc}")
                if remote:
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
                else:
                    stop(list(active))
        now = time.monotonic()
        for key, (direction, trigger, next_at) in list(held_jogs.items()):
            if key not in active and now >= next_at:
                held_jogs[key] = direction, trigger, now + 0.25
                jog(key, direction)
        update_start_button()
        root.after(100, poll)

    if remote_mode:
        reconnect_button = ttk.Button(header, text="Reconnect Orin", command=reconnect)
        reconnect_button.pack(side="right", padx=(12, 0))
    if a.manual_zero:
        zero_button = ttk.Button(header, text="Set current pose as 0°", command=zero_pose)
        zero_button.pack(side="right", padx=(12, 0))
    start_button = ttk.Button(
        root, text="SEND ENTERED TARGETS" if use_entered_targets else "START SELECTED", command=start
    )
    controls_row = 2 + len(MOTOR_AXES)
    start_button.grid(row=controls_row, column=0, columnspan=3, sticky="ew", padx=8, pady=8)
    ttk.Button(root, text="STOP ALL", command=lambda: stop(a.verified if a.live else MOTOR_AXES)).grid(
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
    ttk.Label(options, text="Speed cap °/s").pack(side="left", padx=(12, 4))
    ttk.Entry(options, textvariable=speed_setting, width=5).pack(side="left")

    ttk.Label(root, textvariable=status, wraplength=680).grid(
        row=controls_row + 2, column=0, columnspan=6, pady=6
    )
    ttk.Label(root, textvariable=readiness, wraplength=600).grid(
        row=controls_row + 3, column=0, columnspan=6, pady=(0, 6)
    )
    root.rowconfigure(controls_row + 5, weight=1)
    log_panel.grid(row=controls_row + 5, column=0, columnspan=6, sticky="nsew", padx=8, pady=8)
    ttk.Label(
        root, text="Enter sends the current row. Hold to jog. Releasing finishes the current step. Esc stops all."
    ).grid(row=controls_row + 4, column=0, columnspan=6, pady=(0, 4))

    pressed_keys = set()

    def on_key_press(event):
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
        if root.focus_displayof() is None:
            pressed_keys.clear()
            held_jogs.clear()

    root.bind("<ButtonRelease-1>", lambda _: end_hold("mouse"))
    root.bind("<FocusOut>", lambda _: root.after_idle(clear_holds))
    def limits_changed(*_):
        held_jogs.clear()
        update_start_button()

    for setting in (travel_setting, speed_setting):
        setting.trace_add("write", limits_changed)
    for selected, _, target, speed in fields.values():
        for variable in (selected, target, speed):
            variable.trace_add("write", lambda *_: update_start_button())
    update_start_button()

    def close():
        if remote:
            remote.shutdown()
        elif bus:
            try:
                stop(tuple(active))
            finally:
                bus.shutdown()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    if remote_mode:
        root.after_idle(reconnect)
    root.after_idle(root.focus_force)
    root.after(100, poll)
    root.mainloop()


if __name__ == "__main__":
    main()
