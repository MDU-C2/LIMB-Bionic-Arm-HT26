# Majd
"""Local V11 inspection window. No camera, Orin, or CAN connection."""

import csv
import json
import tkinter as tk
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import SimpleQueue
from threading import Event
from tkinter import filedialog, ttk

from aurora.paths import RECORDINGS_DIRECTORY
from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.can_protocol import MOTOR_AXES
from aurora.robot.v11_check import OUT, PREVIEW, audit
from aurora.simulation.dmp.v11_trials import cases, sweep


def simulate(cancel):
    from aurora.simulation.dmp import v11

    try:
        v11.initialize()
        result = v11.summarize(v11.simulate(cancel=cancel))
        PREVIEW.parent.mkdir(parents=True, exist_ok=True)
        v11.save_result(PREVIEW.parent, result, False)
        if not result["passed"]:
            reason = result.get("stop_reason") or "one or more checks failed"
            raise ValueError(f"V11 stopped: {reason}. Replay unavailable.")
    finally:
        if v11.p.isConnected():
            v11.p.disconnect()


def read_json(path):
    if path.is_file():
        return json.loads(path.read_text(encoding="utf-8"))
    return {}


def table(parent, columns, rows):
    frame = ttk.Frame(parent)
    frame.pack(fill="both", expand=True, pady=8)
    view = ttk.Treeview(frame, show="headings", columns=list(columns), height=rows, selectmode="browse")
    for title, width in columns.items():
        view.heading(title, text=title, anchor="w")
        view.column(title, width=width, minwidth=54)
    scroll = ttk.Scrollbar(frame, command=view.yview)
    view.configure(yscrollcommand=scroll.set)
    scroll.pack(side="right", fill="y")
    view.pack(fill="both", expand=True)
    view.tag_configure("warn", foreground="#903715", background="#fff3e7")
    return view


def pair(low, high):
    return f"{low:.1f}  to  {high:.1f}"


class Lab:
    def __init__(self, root):
        self.root = root
        self.closing, self.cancel = Event(), Event()
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = self.bundle = self.plan = None
        self.messages = SimpleQueue()
        self.buttons = []
        root.title("AURORA   |   V11 offline checks")
        root.protocol("WM_DELETE_WINDOW", self.closing.set)
        root.minsize(900, 640)
        header = tk.Frame(root, background="#172033", padx=20, pady=15)
        header.pack(fill="x")
        tk.Label(header, text="Cup transfer   /   V11", background="#172033", foreground="white",
                 font=("Segoe UI", 16, "bold")).pack(side="left")
        tk.Label(header, text="OFFLINE    /    NO MOTOR OUTPUT", background="#172033",
                 foreground="#97e8cd", font=("Segoe UI", 10, "bold")).pack(side="right")
        footer = ttk.Frame(root, padding=(14, 5, 14, 12))
        footer.pack(side="bottom", fill="x")
        self.status = tk.StringVar(value="Ready")
        ttk.Label(footer, textvariable=self.status, wraplength=620).pack(side="left")
        ttk.Button(footer, text="Results folder", command=lambda: webbrowser.open(OUT.as_uri())).pack(side="right")
        self.stop = ttk.Button(footer, text="Cancel task", command=self.cancel.set, state="disabled")
        self.stop.pack(side="right", padx=6)
        tabs = ttk.Notebook(root)
        tabs.pack(fill="both", expand=True, padx=14, pady=12)
        path, dry, trials, video = [ttk.Frame(tabs, padding=12) for _ in range(4)]
        for tab, title in zip((path, dry, trials, video),
                              ("Motor limits", "Virtual commands", "Robustness", "Compare video"), strict=True):
            tabs.add(tab, text=f"  {title}  ")
        actions = ttk.Frame(path)
        actions.pack(fill="x")
        self.button(actions, "Simulate lab setup", lambda: self.check(True))
        self.button(actions, "Check saved path", self.check)
        self.button(actions, "Calibration file...", lambda: self.choose("bundle"))
        self.button(actions, "Taught plan...", lambda: self.choose("plan"))
        self.button(actions, "Reset to example", self.reset)
        self.summary = tk.StringVar()
        ttk.Label(path, textvariable=self.summary, wraplength=825).pack(anchor="w", pady=(10, 0))
        self.axes = table(path, {"Motor": 172, "Target (deg)": 120, "Limits (deg)": 120,
            "Peak / cap (deg/s)": 146, "Sim RMS (deg)": 114, "Review": 148}, 10)
        self.detail = tk.StringVar()
        self.axes.bind("<<TreeviewSelect>>", self.show_detail)
        ttk.Label(path, textvariable=self.detail, wraplength=830, foreground="#8c3a15").pack(anchor="w")
        ttk.Label(dry, text="Nine endpoint poses with synthetic feedback. Click a stage for its target frames.").pack(anchor="w")
        self.poses = table(dry, {"Stage": 135, "Axes": 450, "Targets": 90}, 9)
        self.poses.bind("<<TreeviewSelect>>", self.show_frames)
        self.frames = tk.StringVar()
        ttk.Label(dry, textvariable=self.frames, font=("Consolas", 10)).pack(anchor="w")
        self.blockers = tk.StringVar()
        ttk.Label(dry, textvariable=self.blockers, wraplength=840, foreground="#8c3a15").pack(anchor="w", pady=6)
        self.build_trials(trials)
        self.build_video(video)
        OUT.mkdir(exist_ok=True, parents=True)
        self.refresh_trials()
        if PREVIEW.is_file():
            self.check()
        else:
            self.summary.set("Simulate the lab setup here or run Cup transfer (V11) first.")
        self.poll()

    def button(self, row, text, action):
        button = ttk.Button(row, text=text, command=action)
        button.pack(side="left", padx=(0, 6))
        self.buttons.append(button)

    def choose(self, attr):
        path = filedialog.askopenfilename(parent=self.root, filetypes=[("JSON file", "*.json")])
        if path:
            setattr(self, attr, Path(path))
            self.check()

    def reset(self):
        self.bundle = self.plan = None
        self.check()

    def check(self, rerun=False):
        for tree in (self.axes, self.poses):
            tree.delete(*tree.get_children())
        self.detail.set("")
        self.frames.set("")
        self.blockers.set("")
        self.summary.set("Waiting for the check to complete.")

        def work():
            if rerun:
                simulate(self.cancel)
            if self.cancel.is_set():
                raise InterruptedError("Check cancelled.")
            report = audit(bundle=self.bundle, plan=self.plan)
            return report, read_json(PREVIEW.with_name("result.json"))

        self.start("Simulating..." if rerun else "Checking all commands...", work, self.fill, cancellable=rerun)

    def fill(self, result):
        self.report, metrics = result
        r = self.report
        name = "EXAMPLE" if r["example"] else "LOCAL FILE"
        if self.bundle:
            name += " / " + self.bundle.name
        summary = (f"{name}     |     {r['samples']:,} control steps at {r['hz']} Hz     |     "
                   f"Virtual plan: {r['stage_source']}     |     Rate scale: {r['slowdown_for_rate_caps']:.2f}x longer")
        if "carry_drift_mm" in metrics:
            summary += (f"\nSimulated lift {metrics['min_carry_height_cm']:.2f} cm     |     "
                        f"Drift in hand {metrics['carry_drift_mm']:.2f} mm     |     "
                        f"Peak tilt {metrics['peak_tilt_deg']:.1f} deg     |     "
                        f"Placement error {metrics['final_error_cm'] * 10:.2f} mm")
        self.summary.set(summary)
        for key, row in r["axes"].items():
            issues = row["issues"]
            rms = f"{row['tracking_rms_deg']:.3f}" if "tracking_rms_deg" in row else "Shared curl"
            self.axes.insert("", "end", iid=key, tags=("warn",) if issues else (), values=(
                MOTOR_AXES[key][0], pair(row["min_deg"], row["max_deg"]), pair(row["lower"], row["upper"]),
                f"{row['peak_dps']:.1f}  /  {row['cap_dps']:g}", rms,
                f"{len(issues)} flagged" if issues else "Within profile",
            ))
        self.axes.selection_set("elbow")
        self.blockers.set("\n".join(r["blockers"]))
        self.groups = r["rehearsal"]["target_frames"]
        for i, stage in enumerate(self.groups):
            keys = ", ".join(item["axis"] for item in stage["targets"])
            self.poses.insert("", "end", iid=str(i), values=(stage["stage"], keys, len(stage["targets"])))
        if self.groups:
            self.poses.selection_set("0")
        self.status.set(f"Hardware blocked. {len(self.groups)} virtual poses. Select a motor for details.")

    def show_detail(self, _event):
        if self.axes.selection():
            key = self.axes.selection()[0]
            row = self.report["axes"][key]
            self.detail.set("   |   ".join(row["issues"]) or "Within selected profile. Hardware remains blocked.")

    def show_frames(self, _event):
        if self.poses.selection():
            i = int(self.poses.selection()[0])
            group = self.groups[i]["targets"]
            targets = [req for req in self.report["rehearsal"]["requests"] if req["op"] == "pose"][i]["targets"]
            self.frames.set("\n".join(
                f"{t['axis']:10}  {f['can_id']}   target {t['target']:8.3f} deg   {t['speed']:4g} deg/s   {f['data_hex']}"
                for t, f in zip(targets, group, strict=True)
            ))

    def build_trials(self, tab):
        row = ttk.Frame(tab)
        row.pack(fill="x")
        ttk.Label(row, text=f"Mixed pairs beyond {sum(1 for _ in cases())} standard runs").pack(side="left")
        self.extra = tk.StringVar(value="0")
        ttk.Spinbox(row, from_=0, to=1000, width=6, textvariable=self.extra).pack(side="left", padx=8)
        self.button(row, "Run lab trials", self.run_trials)
        self.trial_summary = tk.StringVar()
        ttk.Label(tab, textvariable=self.trial_summary, wraplength=825).pack(anchor="w", pady=8)
        self.trials = table(tab, {"Case": 158, "Result": 94, "Lift (cm)": 85, "Peak tilt": 88,
                                   "Error (cm)": 90, "Contact steps": 100, "Release": 78, "Retry": 62}, 13)
        ttk.Label(tab, text="Observed runs start with exact cup XY. The current controller uses simulated "
                  "height, joint and grip feedback. Select a row for details.", wraplength=825).pack(anchor="w")
        self.trial_detail = tk.StringVar()
        ttk.Label(tab, textvariable=self.trial_detail, wraplength=825).pack(anchor="w")
        self.trials.bind("<<TreeviewSelect>>", self.show_trial_detail)

    def show_trial_detail(self, _event):
        selected = self.trials.selection()
        if selected:
            self.trial_detail.set(self.trial_notes.get(selected[0], ""))

    def refresh_trials(self, _report=None):
        report = read_json(OUT / "robustness.json")
        if not report or not (OUT / "trials.csv").is_file():
            self.trial_summary.set("No results yet. Each trial runs a complete physics simulation.")
            return
        text = f"Last sweep     {report['passed']} / {report['total']} passed     |     Seed {report['seed']}"
        for key, label in (("offset", "Fixed XY"), ("observed", "Observed XY"),
                           ("mixed", "Mixed fixed"), ("observed_mixed", "Mixed observed")):
            num, den = report.get(key, (0, 0))
            if den:
                text += f"     |     {label} {num}/{den}"
        self.trial_summary.set(text)
        self.trial_detail.set("")
        self.trial_notes = {}
        self.trials.delete(*self.trials.get_children())
        with (OUT / "trials.csv").open(newline="", encoding="utf-8") as file:
            for row in csv.DictReader(file):
                passed = row["passed"] == "True"
                released = row["released"] == "True"
                item = self.trials.insert("", "end", tags=() if passed else ("warn",), values=(
                    row["name"], "Pass" if passed else "Fail",
                    f"{float(row['min_carry_height_cm']):.2f}" if released else "—",
                    f"{float(row['peak_tilt_deg']):.1f}",
                    f"{float(row['final_error_cm']):.2f}" if released else "—",
                    row["arm_table_contact_steps"], "Yes" if released else "No", row.get("retries", "-"),
                ))
                details = [row["name"]]
                if row.get("retry_reason"):
                    details.append("Retried after " + row["retry_reason"])
                if row.get("stop_reason"):
                    details.append("Stopped: " + row["stop_reason"])
                else:
                    details.append(f"Home error {float(row['home_error_mm']):.2f} mm")
                self.trial_notes[item] = "   |   ".join(details)

    def run_trials(self):
        try:
            extra = int(self.extra.get())
        except ValueError:
            self.status.set("Choose a whole number of mixed pairs.")
            return
        self.start("Starting trials...", lambda: sweep(extra, progress=self.messages.put,
                                                       cancel=self.cancel), self.refresh_trials)

    def build_video(self, tab):
        saved = read_json(OUT / "comparison.json")
        self.video = tk.StringVar(value=saved.get("video", ""))
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=(5, 12))
        self.button(row, "Recording...", self.choose_video)
        ttk.Entry(row, textvariable=self.video).pack(side="left", expand=True, fill="x")
        ttk.Label(tab, text="Enter video times in seconds. The clip runs from reach to release. "
                  "Optional carry times align the sideways motion.", wraplength=840).pack(anchor="w")
        row = ttk.Frame(tab)
        row.pack(fill="x", pady=12)
        self.times = []
        values = [saved.get("start", 0), saved.get("end", 6), *(saved.get("carry") or ["", ""])]
        for label, value in zip(("Clip start", "Clip end", "Carry start", "Carry end"), values, strict=True):
            ttk.Label(row, text=label).pack(side="left")
            var = tk.StringVar(value=value)
            ttk.Entry(row, width=7, textvariable=var).pack(side="left", padx=(5, 18))
            self.times.append(var)
        self.button(row, "Render MP4", self.render)
        self.button(row, "Play last", self.play)
        self.image = ttk.Label(tab)
        self.image.pack(pady=5)

    def choose_video(self):
        path = filedialog.askopenfilename(parent=self.root, initialdir=RECORDINGS_DIRECTORY,
                                          filetypes=[("Video", "*.mp4 *.avi *.mov *.mkv")])
        if path:
            self.video.set(path)

    def render(self):
        from aurora.simulation.dmp.v11_compare import compare

        video = Path(self.video.get())
        values = [v.get().strip().replace(",", ".") for v in self.times]
        try:
            start, end = map(float, values[:2])
            carry = list(map(float, values[2:])) if any(values[2:]) else None
        except ValueError:
            self.status.set("Check the two clip times and any carry times.")
            return
        if not video.is_file():
            self.status.set("Select a local video.")
            return
        self.start("Preparing video...", lambda: compare(video, start, end, carry, progress=self.messages.put,
                                                        cancel=self.cancel), self.play)

    def play(self, _path=None):
        import cv2

        path = OUT / "comparison.mp4"
        if not path.is_file():
            self.status.set("Render a comparison first.")
            return
        self.release_video()
        self.player = cv2.VideoCapture(str(path))
        self.status.set("Playing the last saved comparison.")
        self.frame()

    def frame(self):
        import cv2

        ok, image = self.player.read()
        if not ok:
            self.release_video()
            return
        image = cv2.resize(image, (824, 318), interpolation=cv2.INTER_AREA)
        self.photo = tk.PhotoImage(data=cv2.imencode(".png", image)[1].tobytes())
        self.image.configure(image=self.photo)
        self.timer = self.root.after(66, self.frame)

    def release_video(self):
        if getattr(self, "player", None) is not None:
            if getattr(self, "timer", None):
                self.root.after_cancel(self.timer)
            self.player.release()
            self.player = None

    def start(self, message, work, done, *, cancellable=True):
        if self.future is not None:
            return
        self.release_video()
        self.cancel.clear()
        self.status.set(message)
        for button in self.buttons:
            button.configure(state="disabled")
        self.stop.configure(state="normal" if cancellable else "disabled")
        self.done = done
        self.future = self.pool.submit(work)

    def poll(self):
        if self.closing.is_set():
            self.cancel.set()
            if self.future is None or self.future.done():
                self.release_video()
                self.pool.shutdown(wait=False)
                self.root.destroy()
                return
        while not self.messages.empty():
            self.status.set(self.messages.get())
        if self.future is not None and self.future.done():
            task, self.future = self.future, None
            self.stop.configure(state="disabled")
            for button in self.buttons:
                button.configure(state="normal")
            try:
                self.status.set("Complete. Results saved locally.")
                self.done(task.result())
            except Exception as exc:
                self.status.set(str(exc))
                if self.done == self.fill:
                    self.summary.set("Check incomplete. No motion is available.")
                print(f"V11 task stopped: {exc}", flush=True)
        self.root.after(100, self.poll)


def main():
    root = tk.Tk()
    app = Lab(root)
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=app.closing.set)
    print("V11 offline checks ready.", flush=True)
    root.mainloop()


if __name__ == "__main__":
    main()
