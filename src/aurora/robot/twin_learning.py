# Majd, Christian
"""Calibration and simulation experiments for the front camera twin."""

import tkinter as tk
from pathlib import Path
from tkinter import filedialog, ttk

import numpy as np

from aurora.json_utils import write_snapshot
from aurora.paths import REPOSITORY_ROOT
from aurora.robot.axis_mapping import validate_mapping
from aurora.robot.can_protocol import MAX_TRAVEL_DEG, from_can_angle, to_can_angle
from aurora.simulation.interactive.settings import LEFT_ARM_LIMITS_DEG

CUP = REPOSITORY_ROOT / "artifacts/dmp_cup_transfer/playback_diagnostics_dmp_only.npz"
V11 = REPOSITORY_ROOT / "outputs/v11/cup/preview.npz"
V11_EXTENDED = {"shoulder_y", "elbow_x"}
ORDER = ("elbow_x", "shoulder_y", "shoulder_z", "shoulder_x")
OBSERVED = {"elbow_x": "elbow", "shoulder_y": "updown"}


def fit_scale(samples, original):
    """Fit through the captured zero. Reject a reversed axis or a poor fit."""
    if len(samples) < 3:
        raise ValueError("Capture at least three different stationary positions.")
    x, y = np.asarray(samples, dtype=float).T
    if not np.isfinite([x, y]).all() or np.ptp(x) < 5 or len(set(np.round(x))) < 3:
        raise ValueError("Use three distinct positions spanning at least 5°.")
    gain = float(x @ y / (x @ x))
    residual = float(np.sqrt(np.mean((gain * x - y) ** 2)))
    if not .1 <= abs(gain) <= 4 or not .7 <= gain / original <= 1.3 or residual > 1:
        raise ValueError("Inconsistent calibration. Check direction, reference and camera alignment.")
    return gain, residual


class Rollout:
    def __init__(self, path):
        from aurora.simulation.dmp.trajectory_io import load_dmp_signals, load_dmp_trajectory

        self.wrist = None
        if path == V11:
            if not path.is_file():
                raise ValueError("Run Cup transfer (V11) successfully first.")
            from aurora.robot.v11_check import read_trace

            trace = read_trace(path)["trajectory"]
            if trace.ndim != 2 or trace.shape[1] != 7 or not np.isfinite(trace).all():
                raise ValueError("Invalid V11 replay.")
            self.time = trace[:, 0]
            angles = np.radians(trace[:, 1:5])
            self.wrist = trace[:, 5]
            self.grip = trace[:, 6]
            if ((self.wrist < 0) | (self.wrist > 140) | (self.grip < 0) | (self.grip > 1.5)).any():
                raise ValueError("Invalid V11 wrist or finger target.")
        elif path == CUP:
            with np.load(path, allow_pickle=False) as data:
                self.time = data["time_s"]
                angles = data["commanded_actuator_rad"]
            self.grip = None
        else:
            angles, dt = load_dmp_trajectory(path)
            self.time = np.arange(len(angles)) * dt
            self.grip = load_dmp_signals(path).get("grip_target")
        self.q = np.degrees(angles) * [1, 1, -1, 1]
        if (self.q.shape != (len(self.time), 4) or len(self.time) < 2 or self.time[0] != 0
                or not np.isfinite(self.time).all() or not (np.diff(self.time) > 0).all()
                or not np.isfinite(self.q).all()):
            raise ValueError("Invalid DMP timing or joint data.")
        self.clipped = []
        for i, axis in enumerate(ORDER):
            limit = LEFT_ARM_LIMITS_DEG[axis]
            bounded = np.clip(self.q[:, i], limit.lower, self.upper(axis))
            if np.max(abs(bounded - self.q[:, i])) > .001:
                self.clipped.append(axis)
            self.q[:, i] = bounded
        self.bias = np.zeros_like(self.q)
        self.samples = []

    def upper(self, axis):
        return 90 if self.wrist is not None and axis in V11_EXTENDED else LEFT_ARM_LIMITS_DEG[axis].upper

    def sample(self, elapsed):
        pose = {axis: float(np.interp(elapsed, self.time, self.q[:, i] + self.bias[:, i]))
                for i, axis in enumerate(ORDER)}
        if self.wrist is not None:
            pose["wrist_rotation"] = float(np.interp(elapsed, self.time, self.wrist))
        grip = None if self.grip is None else float(np.interp(elapsed, self.time, self.grip))
        return pose, grip

    def learn(self):
        """One bounded ILC iteration, restricted to aligned simulator comparisons."""
        if len(self.samples) < 10:
            raise ValueError("Replay a complete trial with matched camera measurements first.")
        t, elbow, lift = np.asarray(self.samples).T
        if (not np.isfinite([t, elbow, lift]).all() or t[0] > .25 or self.time[-1] - t[-1] > .25
                or np.max(np.diff(t)) > .35 or np.min(np.diff(t)) <= 0):
            raise ValueError("Incomplete or unsynchronised trial. Repeat the comparison.")
        candidate = self.bias.copy()
        for i, values in enumerate((elbow, lift)):
            error = self.q[:, i] - np.interp(self.time, t, values)
            if np.max(abs(error)) > 5:
                raise ValueError("Mismatch over 5°. Check timing and reference before learning.")
            limit = LEFT_ARM_LIMITS_DEG[ORDER[i]]
            bias = np.clip(self.bias[:, i] + .2 * error, -1, 1)
            candidate[:, i] = np.clip(self.q[:, i] + bias, limit.lower, self.upper(ORDER[i])) - self.q[:, i]
        self.bias = candidate
        self.samples.clear()


class Follow:
    """Drag only. No actuation on enable, replay, focus return or reacquisition."""

    def __init__(self, motion, mapping):
        self.motion = motion
        self.mapping = mapping
        self.stream = motion.stream
        self.axis = None
        self.history = []

    def release(self):
        axis, self.axis = self.axis, None
        if axis:
            key = OBSERVED[axis]
            if key in self.stream.started:
                self.stream.forget(key)
                self.motion.remote.send("stop", axis=key)
        self.history.clear()

    def update(self, now, tracker, desired, correct):
        axis = self.axis
        if not axis:
            return
        key = OBSERVED[axis]
        m = self.motion
        if (m.state != "enabled" or m.stages is not None or not tracker.fresh(now)
                or now - tracker.stamp > .25 or key not in m.axes or key not in m.readings):
            raise ValueError("Drag stopped. Check motion enable, joint limits and camera tracking.")
        reading, stamp = m.readings[key]
        raw = reading["angle"]
        current = from_can_angle(key, raw)
        row = self.mapping[key]
        gain = row["sim_per_robot"]
        observed = (tracker.pose[axis] - row["sim_zero"]) / gain
        goal = (desired - row["sim_zero"]) / gain
        if not np.isfinite([observed, goal, current]).all() or abs(observed - current) > 5:
            raise ValueError("Camera and CAN disagree. Check calibration.")
        if not self.history or tracker.stamp > self.history[-1][0]:
            self.history = (self.history + [(tracker.stamp, current - observed)])[-5:]
        if correct and len(self.history) == 5:
            errors = np.array([v for _, v in self.history])
            if np.ptp(errors) > 1.5:
                raise ValueError("Unstable camera estimate. Check tracking.")
            if abs(errors.mean()) > .3:
                goal += float(np.clip(errors.mean() * .5, -.5, .5))
        next_target = current + float(np.clip(goal - current, -.34, .34))
        if abs(next_target - observed) > 5:
            raise ValueError("Camera estimate too far from the target.")
        if abs(goal - current) <= .12:
            if key in self.stream.started:
                self.stream.forget(key)
                m.remote.send("stop", axis=key)
            return
        self.stream.update(m.remote, key, now, (raw, stamp), to_can_angle(key, goal), 1.,
                           dict(travel=MAX_TRAVEL_DEG[key], speed_limit=1.), m.taught[key], 0.)

def edit_map(parent, mapping, report):
    window = tk.Toplevel(parent)
    window.title("Axis map • save for the next twin session")
    fields = {}
    for i, label in enumerate(("Motor", "Sim at boot (°)", "Signed sim ° per motor °")):
        ttk.Label(window, text=label).grid(row=0, column=i, padx=8)
    for i, (motor, axis) in enumerate(mapping.items(), 1):
        ttk.Label(window, text=motor).grid(row=i, column=0)
        fields[motor] = {}
        for j, field in enumerate(("sim_zero", "sim_per_robot"), 1):
            value = tk.StringVar(value=str(axis[field]))
            fields[motor][field] = value
            ttk.Entry(window, textvariable=value, width=15).grid(row=i, column=j, padx=6, pady=4)
    note = tk.StringVar(value="Enter the signed scales you verified for this arm.")
    ttk.Label(window, textvariable=note, wraplength=420).grid(row=6, column=0, columnspan=3)

    def save():
        try:
            result = {key: {k: float(v.get()) for k, v in row.items()} for key, row in fields.items()}
            validate_mapping(result)
            name = filedialog.asksaveasfilename(parent=window, defaultextension=".json",
                                                initialfile="arm-map.json")
            if name:
                write_snapshot(Path(name), result)
                report("Saved axis map. Choose it in Camera arm twin on the next launch.")
                window.destroy()
        except (ValueError, OSError) as exc:
            note.set(str(exc))

    ttk.Button(window, text="Save map as…", command=save).grid(row=7, column=0, columnspan=3, pady=6)


class Preview:
    def __init__(self, parent, report, clock):
        self.report, self.clock = report, clock
        self.rollout = self.start = self.grip = None
        self.complete = False
        bar = ttk.Frame(parent)
        bar.grid(row=13, column=0, columnspan=4, sticky="w")
        for text, action in (("V11 replay", lambda: self.load(V11)), ("Arm DMP", lambda: self.load(CUP)),
                             ("Load DMP folder…", self.choose),
                             ("Replay", self.play), ("Stop preview", self.stop),
                             ("Learn from replay", self.learn), ("Reset learning", self.reset)):
            ttk.Button(bar, text=text, command=action).pack(side="left", padx=2)
        self.progress = tk.StringVar(value="DMP preview • simulator only")
        ttk.Label(parent, textvariable=self.progress).grid(row=14, column=0, columnspan=4, sticky="w")

    def choose(self):
        folder = filedialog.askdirectory()
        if folder:
            self.load(Path(folder))

    def load(self, path):
        self.stop()
        self.rollout = None
        try:
            self.rollout = Rollout(path)
            self.play()
        except (ValueError, OSError, KeyError, IndexError, TypeError) as exc:
            self.report(f"Cannot load DMP. {exc}")

    def play(self):
        if not self.rollout:
            self.report("Choose a DMP first.")
            return
        self.complete = False
        self.rollout.samples.clear()
        self.start = self.clock()
        if self.rollout.clipped:
            self.report("Simulation only. Limited to model range on " + ", ".join(self.rollout.clipped))
        else:
            self.report("Playing in simulation only. Match the movement on camera to compare.")

    def stop(self):
        self.start = self.grip = None
        self.complete = False
        self.progress.set("DMP preview stopped.")

    def update(self, now, tracker, sliders):
        if self.start is None:
            return
        r = self.rollout
        elapsed = now - self.start
        pose, self.grip = r.sample(elapsed)
        for key, value in pose.items():
            sliders[key].set(value)
        if tracker.fresh(now):
            t = tracker.stamp - self.start
            if t >= 0 and (not r.samples or t > r.samples[-1][0]):
                r.samples.append((t, tracker.pose["elbow_x"], tracker.pose["shoulder_y"]))
        self.progress.set(f"Simulator only • {elapsed:.1f} / {r.time[-1]:.1f} s • {len(r.samples)} camera samples")
        if elapsed >= r.time[-1]:
            self.start = None
            self.complete = True
            self.report("DMP finished. Learn only if the camera saw the same synchronised movement.")

    def learn(self):
        if not self.complete:
            self.report("Finish a matched camera trial first.")
            return
        try:
            self.rollout.learn()
            self.complete = False
            self.report("Applied a preview correction of at most 1°. Replay to compare.")
        except ValueError as exc:
            self.report(str(exc))

    def reset(self):
        self.stop()
        if self.rollout:
            self.rollout.bias.fill(0)
            self.report("Restored the original trajectory.")
