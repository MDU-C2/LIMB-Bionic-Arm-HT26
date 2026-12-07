# Christian Mokhtar, Majd
"""Preview the thumbs-up sequence or run it through Orin."""

import argparse
import tkinter as tk
from threading import Event
from tkinter import messagebox, ttk

from aurora.recording.common import enable_ctrl_break_as_interrupt
from aurora.robot.can_protocol import AXES
from aurora.robot.demo_sequence import DEMO_AXES, DEMO_DEFAULTS, DEMO_PROTOCOL, build_sequence
from aurora.robot.orin_connection import RemoteBench
from aurora.robot.ssh_password import read_password


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--host", default="")
    parser.add_argument("--channel", default="can0")
    parser.add_argument("--password-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if (args.live and not args.host) or (args.password_stdin and not args.live):
        parser.error("Choose an Orin SSH host for live mode.")
    password = read_password() if args.password_stdin else None
    closing = Event()
    enable_ctrl_break_as_interrupt(stdin_stop=True, on_stop=closing.set)

    root = tk.Tk()
    root.title("AURORA | Thumbs-up demo")
    root.columnconfigure(0, weight=1)
    root.rowconfigure(0, weight=1)
    body = ttk.Frame(root, padding=16)
    body.grid(sticky="nsew")
    body.columnconfigure(0, weight=1)
    body.rowconfigure(8, weight=1)
    mode = "Live CAN through Orin" if args.live else "Preview on this PC"
    ttk.Label(body, text=mode, font=("TkDefaultFont", 14, "bold")).grid(sticky="w")
    ttk.Label(
        body,
        text="Open hand → lift → rotate → elbow → wrist → thumbs up",
    ).grid(sticky="w", pady=(4, 12))

    settings = {}
    feedback = {}
    for row, axis in enumerate(DEMO_DEFAULTS, start=2):
        label = "Wrist (timed)" if axis == "wrist" else AXES[axis][0]
        ttk.Label(body, text=label).grid(row=row, column=0, sticky="w", pady=3)
        settings[axis] = tk.StringVar(value=str(DEMO_DEFAULTS[axis]))
        ttk.Entry(body, textvariable=settings[axis], width=9).grid(row=row, column=1, padx=8)
        if args.live and axis in DEMO_AXES:
            feedback[axis] = tk.StringVar(value="Waiting for angle")
            ttk.Label(body, textvariable=feedback[axis], width=19).grid(
                row=row, column=2, sticky="w"
            )

    status = tk.StringVar(value="Connecting to Orin…" if args.live else "Enter targets in degrees.")
    ttk.Label(body, textvariable=status, wraplength=485).grid(
        row=7,
        column=0,
        columnspan=3,
        sticky="w",
        pady=(8, 4),
    )
    log = tk.Text(body, height=11, width=65, state="disabled", wrap="word")
    log.grid(row=8, column=0, columnspan=3, sticky="nsew")

    def report(message):
        status.set(message)
        print(message, flush=True)
        log.configure(state="normal")
        log.insert("end", message + "\n")
        log.see("end")
        log.configure(state="disabled")

    remote = None
    pending = False

    def start():
        nonlocal pending
        try:
            targets = {
                axis: float(value.get().strip().replace(",", "."))
                for axis, value in settings.items()
            }
            steps = tuple(build_sequence(targets))
            if not args.live:
                for step in steps:
                    report(step.label)
                report("Preview finished.")
                return
            if not messagebox.askyesno(
                "Start physical demo",
                "Confirm the supported, unloaded arm is at firmware 0°, with clearance for the entered "
                "targets. Verify the directions, wrist at 0°, compatible hand and open-loop arm firmware, "
                "and the physical power cutoff before starting.",
                parent=root,
            ):
                return
            remote.send("start_demo", targets=targets)
            pending = True
            start_button.state(["disabled"])
            stop_button.state(["!disabled"])
        except (ValueError, OSError) as error:
            report(str(error))

    def stop():
        if remote is None:
            return
        try:
            remote.send("stop_demo")
            start_button.state(["disabled"])
            stop_button.state(["disabled"])
            status.set("STOP requested. Verify at the arm.")
        except OSError as error:
            report(f"Orin connection failed: {error}. Use the physical cutoff.")

    buttons = ttk.Frame(body)
    buttons.grid(row=6, column=0, columnspan=3, sticky="w", pady=(8, 0))
    start_button = ttk.Button(
        buttons, text="Start live demo" if args.live else "Show sequence", command=start
    )
    start_button.pack(side="left")
    stop_button = ttk.Button(buttons, text="Stop demo", command=stop)
    if args.live:
        start_button.state(["disabled"])
        stop_button.state(["disabled"])
        stop_button.pack(side="left", padx=8)
        root.bind("<Escape>", lambda _event: stop())

    def tick():
        nonlocal pending
        if closing.is_set():
            root.destroy()
            return
        if remote is not None:
            exited = remote.process.poll() is not None
            for event in remote.drain(child_exited=exited):
                kind = event["event"]
                if kind == "angle" and event["axis"] in feedback:
                    feedback[event["axis"]].set(f"{event['angle']:+.2f}° estimated")
                elif kind == "ready" and event["version"] == DEMO_PROTOCOL:
                    report("Connected. Ready to check the start pose.")
                    start_button.state(["!disabled"])
                elif kind in {"progress", "error", "fault", "complete", "log"}:
                    report(event["message"])
                    if kind == "error" and pending:
                        pending = False
                        start_button.state(["!disabled"])
                        stop_button.state(["disabled"])
                    if kind == "complete":
                        pending = False
                        stop_button.state(["disabled"])
            if exited:
                start_button.state(["disabled"])
                stop_button.state(["disabled"])
                if remote.process.returncode and pending:
                    report("Orin demo ended early. Verify the arm has stopped.")
                return
            try:
                remote.heartbeat()
            except OSError:
                report("Orin disconnected. Verify the arm has stopped.")
                start_button.state(["disabled"])
                stop_button.state(["disabled"])
                return
        root.after(60, tick)

    try:
        if args.live:
            try:
                remote = RemoteBench(
                    args.host,
                    args.channel,
                    DEMO_AXES,
                    password=password,
                    action="demo",
                )
            except (OSError, ValueError) as error:
                report(str(error))
        root.after(60, tick)
        root.mainloop()
    finally:
        if remote is not None:
            remote.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
