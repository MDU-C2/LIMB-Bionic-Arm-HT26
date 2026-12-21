# Majd
"""Inspect historical outputs. No pathway from saved joint values to CAN."""

import tkinter as tk
from math import pi, radians
from pathlib import Path
from time import monotonic
from tkinter import filedialog, messagebox, ttk

from aurora.robot.can_protocol import (
    AXES,
    FEEDBACK_TIMEOUT,
    MOTOR_AXES,
    SERVO_LIMITS,
    from_can_angle,
)
from aurora.robot.joint_memory import DIRECTORY, read_snapshot


def pose_angles(doc, mapping):
    """Use a calibrated simulator map. Reject mixed sessions and out-of-model angles."""
    from aurora.robot.axis_mapping import MOTOR_TO_SIM, simulator_target
    from aurora.simulation.model.joint_limits import finger_joint_angles_rad

    angles = {}
    missing = []
    calibration = doc.get("calibration", {})
    references = calibration.get("reference_can_deg", {}) if isinstance(calibration, dict) else None
    if not isinstance(references, dict):
        raise ValueError("Invalid saved calibration reference.")
    for key, row in doc["joints"].items():
        if not row or row["session"] != doc["session"]:
            missing.append(key)
            continue
        if key in MOTOR_TO_SIM:
            degrees = row["degrees"]
            if key in AXES and key in references:
                # Saved degrees already use operator signs, offsets are still raw CAN angles.
                reference = references[key]
                if type(reference) not in (int, float) or not abs(reference) <= 90:
                    raise ValueError(f"{key}: invalid saved reference.")
                degrees -= from_can_angle(key, reference)
            angles[MOTOR_TO_SIM[key]] = radians(simulator_target(mapping, key, degrees))
        else:
            curl = 1.5 * row["degrees"] / SERVO_LIMITS[key][0]
            for name, angle in finger_joint_angles_rad(curl).items():
                if name.startswith(key + "_"):
                    angles[name] = angle
    if missing:
        raise ValueError("No combined preview. Missing this session: " + ", ".join(missing))
    return angles


def render_pose(doc, mapping):
    """Two views of the saved estimate, using the same URDF as the camera twin."""
    import numpy as np
    import pybullet as p
    from pybullet_utils.bullet_client import BulletClient

    from aurora.simulation.interactive.arm_control import build_joint_index_map
    from aurora.simulation.model.robot_model import load_left_arm

    angles = pose_angles(doc, mapping)
    client = BulletClient(connection_mode=p.DIRECT)
    try:
        body = load_left_arm(client, (0, 0, .75), p.getQuaternionFromEuler((0, 0, pi)))
        joints = build_joint_index_map(body, client)
        for key, angle in angles.items():
            client.resetJointState(body, joints[key], angle)
        points = np.array([client.getLinkState(body, j)[0] for j in joints.values()] + [(0, 0, .75)])
        center = (points.max(axis=0) + points.min(axis=0)) / 2
        radius = np.max(np.linalg.norm(points - center, axis=1)) + .10
        views = []
        for yaw in (0, 90):
            view = p.computeViewMatrixFromYawPitchRoll(center.tolist(), radius * 2.6, yaw, -10, 0, 2)
            proj = p.computeProjectionMatrixFOV(48, 1.32, .03, 5)
            data = client.getCameraImage(396, 300, view, proj, renderer=p.ER_TINY_RENDERER)
            views.append(np.asarray(data[2], dtype=np.uint8).reshape(300, 396, 4)[:, :, :3])
        return b"P6\n792 300\n255\n" + np.hstack(views).tobytes()
    finally:
        client.disconnect()


def describe(row):
    if not row:
        return "No report"
    value = f"{row['degrees']:+.2f}°"
    if "pulse" in row:
        return f"{value}   {row['pulse']} µs"
    if "count" in row:
        return f"{value}   {row['count']:+d} STEP"
    return value + "   CAN"


def memory_window(parent, memory=None, mapping=None):
    """Separate history from current reports and never populate live fields."""
    if memory is None:
        path = filedialog.askopenfilename(parent=parent, title="Open saved joint memory",
                                          initialdir=DIRECTORY, filetypes=[("Joint memory", "*.json")])
        if not path:
            return
        try:
            doc = read_snapshot(Path(path))
        except (ValueError, OSError) as exc:
            messagebox.showerror("Joint memory", str(exc), parent=parent)
            return
    else:
        doc = memory.previous

    win = tk.Toplevel(parent)
    win.title("AURORA | Joint memory • read only")
    pane = ttk.Frame(win, padding=14)
    pane.pack(fill="both", expand=True)
    title = "No previous run"
    if doc:
        title = f"{doc['host']} / {doc['channel']}    {doc['saved_at'][:19].replace('T', ' ')} UTC"
        title += "    Clean exit" if doc["clean_exit"] else "    Interrupted or still open"
    ttk.Label(pane, text=title, font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
    ttk.Label(pane, text="Saved values are historical estimates. Compare the physical reference before enabling.").pack(
        anchor="w", pady=(3, 10))
    table = ttk.Treeview(pane, columns=("joint", "saved", "when", "live", "encoder"),
                         show="headings", height=len(MOTOR_AXES))
    for key, label, width in (("joint", "Joint", 152), ("saved", "Saved output", 185),
                              ("when", "Reported (UTC)", 148), ("live", "Current output", 185),
                              ("encoder", "Encoder − estimate", 140)):
        table.heading(key, text=label, anchor="w")
        table.column(key, width=width, anchor="w")
    table.pack(fill="x")
    table.tag_configure("old", foreground="#8b5312")
    for key in MOTOR_AXES:
        table.insert("", "end", iid=key)
    state = ttk.Label(pane, wraplength=800)
    state.pack(anchor="w", pady=(8, 2))
    ttk.Label(pane, text="STEP count is signed in CAN coordinates. Degrees use operator signs from boot. "
              "Servo PWM is the commanded output.").pack(anchor="w")

    def refresh():
        now = monotonic()
        for key in MOTOR_AXES:
            row = doc["joints"][key] if doc else None
            old = row and row["session"] != doc["session"]
            when = row["at"][:19].replace("T", " ") if row else "—"
            current, delta = "—", None
            if memory:
                delta = memory.encoder_delta(key, now)
                if key in memory.samples:
                    current = (describe(memory.samples[key]) if now - memory.stamps[key] < FEEDBACK_TIMEOUT
                               else "Stale")
            table.item(key, values=(MOTOR_AXES[key][0], describe(row), when, current,
                       "—" if delta is None else f"{delta:+.2f}°"), tags=("old",) if old else ())
        state.configure(text=(memory.error or f"{memory.status}  •  {memory.reason}") if memory
                        else "Offline review. No hardware connection.")
        if memory:
            pane.after(250, refresh)

    refresh()
    if doc:
        info = ttk.Label(pane, wraplength=800, text="Amber rows come from an earlier session.")
        info.pack(anchor="w", pady=(2, 6))
        image = ttk.Label(pane)

        def preview():
            if memory and (memory.confirmed or memory.active):
                info.configure(text="Disable motion first.")
                return
            try:
                from aurora.robot.axis_mapping import load_mapping
                calibrated = mapping
                if calibrated is None:
                    path = filedialog.askopenfilename(parent=win, title="Select calibrated joint map",
                                                      filetypes=[("Axis map", "*.json")])
                    if not path:
                        return
                    calibrated = load_mapping(Path(path))
                image.photo = tk.PhotoImage(master=win, data=render_pose(doc, calibrated), format="PPM")
                image.configure(image=image.photo)
                image.pack()
                info.configure(text="Saved estimate • Front and side. Finger curl is approximate. No live targets changed.")
            except (ImportError, KeyError, ValueError, OSError, RuntimeError) as exc:
                info.configure(text=str(exc))

        ttk.Button(pane, text="Simulate saved pose…", command=preview).pack(anchor="w")
    return win


def ask_reference(parent, connection, on_accept):
    """Non-blocking confirmation so CAN and heartbeat polling can continue."""
    if parent.children.get("check_reference") is not None:
        parent.children["check_reference"].lift()
        return
    win = tk.Toplevel(parent, name="check_reference")
    win.title("Check the physical reference")
    win.transient(parent)
    box = ttk.Frame(win, padding=14)
    box.pack()
    old = connection.memory.previous
    if old:
        text = "Previous session closed normally." if old["clean_exit"] else "Previous session may have been interrupted."
        ttk.Label(box, text=text).pack(anchor="w")
        ttk.Button(box, text="Compare saved outputs…", command=lambda: memory_window(win, connection.memory)).pack(
            anchor="w", pady=(4, 10))
    ttk.Label(box, wraplength=430, justify="left", text=(
        "Check each joint against its physical reference marks. A displayed zero can result from a controller restart. "
        "Confirm the supported, unloaded arm is at the correct reference, the area is clear and the cutoff is available.\n\n"
        "First enable after hand restart may move the fingers and wrist."
    )).pack(anchor="w")

    def accept():
        win.destroy()
        on_accept(connection)

    bar = ttk.Frame(box)
    bar.pack(fill="x", pady=(12, 0))
    ttk.Button(bar, text="Cancel", command=win.destroy).pack(side="left")
    ttk.Button(bar, text="Reference checked • Enable motion", command=accept).pack(side="right")
    win.bind("<Escape>", lambda _event: win.destroy())
