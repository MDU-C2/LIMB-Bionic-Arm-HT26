# Majd, Christian
"""Operator controls for the live tracking report."""

import time
import tkinter as tk
from tkinter import ttk

from aurora.simulation.interactive.tracking_check import JOINTS, STAGES


class TrackingPanel:
    def __init__(self, parent, check, current_input):
        self.check = check
        self.current_input = current_input
        self.window = tk.Toplevel(parent)
        self.window.title("AURORA | Live tracking check")
        self.window.geometry("520x295+615+35")
        self.window.protocol("WM_DELETE_WINDOW", self.hide)
        frame = ttk.Frame(self.window, padding=14)
        frame.pack(fill="both", expand=True)
        self.instruction = tk.StringVar(
            self.window,
            value="Complete Live control setup in the sensor window, then start this check.",
        )
        self.notice = tk.StringVar(self.window)
        mode = "Motor physics" if check.settings["mode"] == "dynamic" else "Direct pose preview"
        ttk.Label(frame, text=mode).pack(anchor="w", pady=(0, 6))
        ttk.Label(frame, textvariable=self.instruction, wraplength=475, justify="left").pack(
            anchor="w", pady=(0, 10)
        )
        ttk.Label(frame, textvariable=self.notice, wraplength=475, justify="left").pack(anchor="w")
        self.reference = ttk.Frame(frame)
        self.reference_title = tk.StringVar(self.window)
        ttk.Label(self.reference, textvariable=self.reference_title, wraplength=475).pack(
            anchor="w"
        )
        reading = ttk.Frame(self.reference)
        reading.pack(anchor="w", pady=6)
        self.angle = ttk.Entry(reading, width=9)
        self.angle.pack(side="left", padx=(0, 7))
        self.mark_button = ttk.Button(reading, text="Mark held angle", command=self.mark)
        self.mark_button.pack(side="left")
        actions = ttk.Frame(frame)
        actions.pack(anchor="w", side="bottom", pady=(10, 0))
        self.next_button = ttk.Button(
            actions, text="Start check", command=self.advance, state="disabled"
        )
        self.next_button.pack(side="left", padx=(0, 8))
        ttk.Button(actions, text="Close", command=self.hide).pack(side="left")

    def show(self):
        self.window.deiconify()
        self.window.lift()

    def hide(self):
        try:
            if self.check.close():
                self.saved()
        except OSError as error:
            self.report_error(error)
            return
        self.window.withdraw()

    def report_error(self, error):
        self.check.fail()
        message = f"Could not save this check. {error}"
        self.notice.set(message)
        print(message, flush=True)

    def saved(self):
        total = sum(stage["samples"] for stage in self.check.results)
        tracked = sum(stage["tracking_samples"] for stage in self.check.results)
        title = (
            "Tracking report saved."
            if self.check.status == "complete"
            else "Partial tracking report saved."
        )
        self.instruction.set(f"{title} Live tracking available for {tracked}/{total} samples.")
        self.notice.set(f"{len(self.check.marks)} independent angle marks\n{self.check.path}")
        print(f"Live tracking check ({self.check.status}): {self.check.path}", flush=True)

    def refresh(self):
        status = self.check.status
        ready = self.check.ready(*self.current_input())
        self.next_button.configure(
            state="normal" if ready and status in {"waiting", "running"} else "disabled"
        )
        self.mark_button.configure(state="normal" if ready else "disabled")
        if status == "running" and not ready:
            self.notice.set(
                "Live tracking paused. Resume or repeat preparation in the sensor window."
            )
        elif status == "running" and self.notice.get().startswith("Live tracking paused"):
            self.notice.set("")

    def advance(self):
        if not self.check.ready(*self.current_input()):
            return
        try:
            if self.check.status == "waiting":
                self.check.start(time.monotonic())
            else:
                self.check.advance()
        except OSError as error:
            self.report_error(error)
            return
        self.reference.pack_forget()
        if self.check.status == "complete":
            self.saved()
            return
        _, instruction, joint = self.check.stage
        self.instruction.set(instruction)
        self.notice.set("")
        if joint:
            field = JOINTS[joint].replace("_", " ")
            self.reference_title.set(
                f"Optional independent {field} angle in degrees. Hold that pose while marking it."
            )
            if joint == "elbow_x":
                self.reference_title.set(
                    self.reference_title.get() + " Use 0° for a straight elbow."
                )
            self.angle.delete(0, "end")
            self.reference.pack(anchor="w", pady=(12, 0))
        self.next_button.configure(
            text="Save report" if self.check.phase + 1 == len(STAGES) else "Next exercise"
        )

    def mark(self):
        if not self.check.ready(*self.current_input()):
            return
        try:
            angle = float(self.angle.get().strip().replace(",", "."))
        except ValueError:
            self.notice.set("Enter the independently measured angle in degrees.")
            return
        try:
            self.check.mark(angle, time.monotonic())
        except ValueError as error:
            self.notice.set(str(error))
            return
        result = self.check.marks[-1]
        self.notice.set(f"Held {angle:g}°. Live estimate {result['human_estimate_deg']:.1f}°.")
