# Majd
"""Manual arm alignment. Only answer fresh Orin prompts while the mouse is held."""

import math
import tkinter as tk
from time import monotonic
from tkinter import ttk

from aurora.robot.can_protocol import AXES, MAX_TRAVEL_DEG, from_can_angle, to_can_angle
from aurora.robot.mug_home import invalidate_home


def checked_offsets(offsets, readings, now):
    if not isinstance(offsets, dict) or offsets.keys() != AXES.keys():
        raise ValueError("Incomplete home position. Check all four arm joints again.")
    for key, offset in offsets.items():
        raw, stamp = readings.get(key, (math.nan, -math.inf))
        if (type(offset) not in (int, float) or not abs(offset) <= MAX_TRAVEL_DEG[key]
                or not 0 <= now - stamp < .5 or not abs(raw - offset) < .001):
            raise ValueError(f"{AXES[key][0]} changed or lost feedback. Check the marks again.")
    return offsets.copy()


class HomingPanel:
    def __init__(self, parent, remote, limits, readings, taught, done):
        self.remote, self.limits, self.readings, self.done = remote, limits, readings, done
        self.held = self.ticket = None
        self.started = self.ending = False
        self.stamp = -math.inf
        self.win = win = tk.Toplevel(parent, name="manual_homing")
        win.title("Manual homing" if remote else "Manual homing • Preview only")
        win.transient(parent)
        body = ttk.Frame(win, padding=16)
        body.pack()
        ttk.Label(body, text="Align the four arm joints" if remote else "Practise homing • No robot connected",
                  font=("TkDefaultFont", 13, "bold")).pack(anchor="w")
        ttk.Label(body, text=(
            "Hold one button to approach the same physical marks used to teach the limits.\n"
            "Release to request STOP. Up to 1°/s and 2° per press. Boot travel caps still apply.\n"
            "Saved limits are inactive until confirmed. The hand stays out of this session."
        ), justify="left").pack(anchor="w", pady=8)
        self.checked = tk.BooleanVar(win)
        self.safety = ttk.Checkbutton(body, variable=self.checked, command=self.refresh,
            text="Arm supported and unloaded, area clear, independent power cutoff tested and within reach")
        self.safety.pack(anchor="w")
        self.start = ttk.Button(body, text="Start manual homing", command=self.begin)
        self.start.pack(anchor="w", pady=8)
        table = ttk.Frame(body)
        table.pack(fill="x")
        self.angles, self.buttons, self.marks = {}, {}, {}
        for col, label in enumerate(("Joint", "From boot", "Hold to move", "Saved limits", "Marks aligned")):
            ttk.Label(table, text=label).grid(row=0, column=col, padx=8)
        for row, (key, (name, *_)) in enumerate(AXES.items(), 1):
            ttk.Label(table, text=name).grid(row=row, column=0, sticky="w")
            self.angles[key] = tk.StringVar(win, "—")
            ttk.Label(table, textvariable=self.angles[key], width=11, anchor="center").grid(row=row, column=1)
            pair = ttk.Frame(table)
            pair.grid(row=row, column=2)
            for direction, symbol in ((-1, "−"), (1, "+")):
                button = ttk.Button(pair, text=symbol, width=6, takefocus=False)
                button.pack(side="left", padx=2, pady=4)
                button.bind("<ButtonPress-1>", lambda _, k=key, d=direction: self.press(k, d))
                button.bind("<Leave>", self.release)
                self.buttons[key, direction] = button
            bounds = "Not taught" if key not in taught else f"{taught[key][0]:g}° to {taught[key][1]:g}°"
            ttk.Label(table, text=bounds).grid(row=row, column=3, padx=8)
            mark = tk.BooleanVar(win)
            box = ttk.Checkbutton(table, variable=mark, command=self.refresh)
            box.grid(row=row, column=4)
            self.marks[key] = mark, box
        self.note = tk.StringVar(win, "Check the bench before starting.")
        ttk.Label(body, textvariable=self.note, width=82, wraplength=565).pack(anchor="w", pady=10)
        actions = ttk.Frame(body)
        actions.pack(fill="x")
        self.confirm = ttk.Button(actions, text="Confirm arm reference", command=self.finish)
        self.confirm.pack(side="right")
        ttk.Button(actions, text="STOP ALL • Cancel (Esc)", command=self.cancel).pack(side="left")
        win.bind("<ButtonRelease-1>", self.release)
        win.bind("<Escape>", self.cancel)
        win.bind("<FocusOut>", self.release)
        win.bind("<Unmap>", self.release)
        win.protocol("WM_DELETE_WINDOW", self.cancel)
        win.grab_set()
        win.focus_set()
        self.refresh()

    def refresh(self):
        idle = not self.ending and self.held is None and self.ticket is not None and monotonic() - self.stamp < .25
        self.start.configure(state="normal" if not self.started and self.checked.get() else "disabled")
        for key in AXES:
            if key in self.readings:
                raw, stamp = self.readings[key]
                text = f"{from_can_angle(key, raw):+.2f}°" if not self.remote or monotonic() - stamp < .5 else "Stale"
                self.angles[key].set(text)
            self.marks[key][1].configure(state="normal" if idle else "disabled")
        for pair, button in self.buttons.items():
            button.configure(state="normal" if idle or pair == self.held else "disabled")
        aligned = all(mark.get() for mark, _ in self.marks.values())
        self.confirm.configure(state="normal" if idle and aligned else "disabled")

    def send(self, operation, **fields):
        try:
            self.remote.send(operation, **fields)
        except OSError:
            self.held = self.ticket = None
            self.ending = True
            self.note.set("Connection lost. Use the independent cutoff and verify the arm.")
            self.refresh()

    def begin(self):
        if self.started or not self.checked.get():
            return
        if self.remote:
            connection = self.remote.memory.data
            try:
                invalidate_home(connection["host"], connection["channel"])
            except OSError as exc:
                self.note.set(f"Cannot clear the previous mug reference: {exc}")
                return
        self.started = True
        self.safety.state(["disabled"])
        self.note.set("Waiting for the arm controllers and stable counts…")
        self.refresh()
        if self.remote:
            self.send("home_begin", bench_checked=True, travel=max(v["travel"] for v in self.limits.values()),
                      caps={k: v["speed_limit"] for k, v in self.limits.items()})
        else:
            self.preview_tick()

    def press(self, axis, direction):
        if self.ending or self.held or not self.ticket or monotonic() - self.stamp >= .25:
            return "break"
        self.held = axis, direction
        for mark, _ in self.marks.values():
            mark.set(False)
        self.note.set(f"{AXES[axis][0]} • Release to stop")
        if self.remote:
            self.send("home_hold", ticket=self.ticket, axis=axis, direction=direction)
        else:
            self.origin = self.readings[axis][0]
        self.ticket = None
        self.refresh()
        return "break"

    def release(self, event=None):
        if self.held:
            self.held = self.ticket = None
            self.note.set("Waiting for STOP and stable counts…")
            if self.remote:
                self.send("home_release")
            self.refresh()

    def observe(self, event):
        if self.ending:
            return
        if event["event"] == "home_limit":
            self.release()
            self.note.set("Press limit or boot travel reached. Release and check the joint.")
        elif event["event"] == "home_prompt":
            if self.held and self.remote and event["moving"]:
                axis, direction = self.held
                self.send("home_hold", ticket=event["ticket"], axis=axis, direction=direction)
            if not self.held:
                self.ticket = event["ticket"] if event["settled"] else None
                self.stamp = monotonic()
                if self.ticket:
                    self.note.set("Counts stable. Visually check each mark before confirming.")
                else:
                    for mark, _ in self.marks.values():
                        mark.set(False)
            self.refresh()

    def finish(self):
        if (self.ending or self.held or not self.ticket or monotonic() - self.stamp >= .25
                or not all(mark.get() for mark, _ in self.marks.values())):
            return
        self.ending = True
        self.refresh()
        if self.remote:
            self.send("home_confirm", ticket=self.ticket, marks_checked=True)
        else:
            self.done({k: self.readings[k][0] for k in AXES})

    def cancel(self, event=None):
        self.held = self.ticket = None
        self.ending = True
        self.refresh()
        if self.remote and self.started:
            self.send("home_cancel")
        self.done(None)

    def preview_tick(self):
        if self.ending:
            return
        if self.held:
            key, direction = self.held
            travel = self.limits[key]["travel"]
            delta = to_can_angle(key, direction * .1 * min(1., self.limits[key]["speed_limit"]))
            raw = self.readings[key][0] + delta
            if abs(raw) > travel or abs(raw - self.origin) > 2.00001:
                self.release()
            else:
                self.readings[key] = raw, monotonic()
        self.observe(dict(event="home_prompt", settled=not self.held, ticket="preview"))
        self.win.after(100, self.preview_tick)
