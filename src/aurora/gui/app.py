# Majd, Christian
"""The AURORA app. Open recording, simulation and firmware tools from here."""

from __future__ import annotations

import argparse
import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path

# Select the project interpreter before importing the installed package.
if __name__ == "__main__" and not __package__:
    argparse.ArgumentParser(description=__doc__).parse_args()
    repository = Path(__file__).resolve().parents[3]
    setup = repository / "scripts" / "setup.ps1"
    start = repository / "Start.command"
    if os.name == "nt" and setup.is_file():
        command = [
            "powershell.exe",
            "-NoLogo",
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-File",
            str(setup),
            "-Start",
        ]
    elif os.name != "nt" and start.is_file():
        command = ["bash", str(start)]
    elif importlib.util.find_spec("aurora") is not None:
        command = [sys.executable, "-m", "aurora.gui.app", *sys.argv[1:]]
        repository = Path.cwd()
    else:
        print(
            "AURORA is not installed in this Python. Run Setup from the checkout first.",
            file=sys.stderr,
        )
        raise SystemExit(2)
    try:
        raise SystemExit(subprocess.call(command, cwd=repository))
    except OSError as error:
        print(f"Could not start AURORA: {error}", file=sys.stderr)
        raise SystemExit(1) from error

import tkinter as tk
from tkinter import messagebox, ttk

from aurora.gui.app_layout import AppLayoutMixin
from aurora.gui.background_tasks import BackgroundTasks
from aurora.gui.ble_dashboard import BleDashboardMixin
from aurora.gui.process_manager import ProcessManagerMixin
from aurora.gui.project_support import (
    ACCENT,
    CONSOLE,
    ERROR,
    INTERACTIVE_SIMULATION_SCRIPT,
    MOVEMENT_RECOGNITION_SCRIPT,
    POSE_RECORDING_SCRIPT,
    RECORDER_DETAILS,
    REPOSITORY_ROOT,
    SUCCESS,
    WARNING,
    FirmwareProject,
    display_path,
    open_path,
    project_path,
    resolve_firmware_tool,
)
from aurora.gui.project_tabs import ROBOT_MONITOR_KEY, ProjectTabsMixin
from aurora.gui.recording_tab import RecordingTabMixin
from aurora.gui.session import ApplicationSession
from aurora.gui.simulation_tabs import SimulationTabsMixin
from aurora.gui.workflow_tools import WorkflowTools

# Application


class ProjectGui(
    AppLayoutMixin,
    BleDashboardMixin,
    RecordingTabMixin,
    SimulationTabsMixin,
    ProjectTabsMixin,
    ProcessManagerMixin,
    ttk.Frame,
):
    """Build the app and share state between its tabs."""

    def __init__(self, window: tk.Tk, *, preferences_path=None) -> None:
        """Build the interface and start the background checks."""
        self.window = window
        self.style = ttk.Style(window)
        self._configure_styles()
        super().__init__(window, style="App.TFrame", padding=(16, 10, 16, 12))

        self._initialize_process_manager()
        self.background_tasks = BackgroundTasks()
        self.simulation_python = None
        self.movement_ai_ready = False
        self.capability_status = "Checking optional capabilities..."

        self.session = ApplicationSession(self, preferences_path)
        self.session.bind(self)
        self.motion_recording = tk.StringVar()
        self.motion_references = tk.StringVar(
            value=str(REPOSITORY_ROOT / self.recording_output.get() / "movement")
        )
        self.loop_pose_playback = tk.BooleanVar(value=False)
        self.motion_ai_status = tk.StringVar()
        self._initialize_recording_state()
        self._initialize_ble_dashboard()
        self.firmware_project = tk.StringVar()
        self.serial_port = tk.StringVar()
        self.robot_monitor_window = None
        self.status = tk.StringVar(value="Ready")

        self.firmware_projects: dict[str, FirmwareProject] = {}
        self.workflow = WorkflowTools(self)

        self.grid(row=0, column=0, sticky="nsew")
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        window.columnconfigure(0, weight=1)
        window.rowconfigure(0, weight=1)

        self._build_header()
        self.main_panes = tk.PanedWindow(
            self, orient="vertical", sashwidth=8, sashrelief="raised", borderwidth=0,
        )
        self.main_panes.grid(row=1, column=0, sticky="nsew")
        self._build_notebook()
        self.notebook.select(self.tabs["info"])
        self._build_activity_panel()

        self._refresh_recording_programs()
        self._refresh_recording_ports()
        self._refresh_recordings()
        self._refresh_firmware()
        self._refresh_info()
        self._update_controls()
        self._set_status("Checking optional capabilities...", "running")
        self._refresh_capabilities()

        self._bind_recording_traces()
        self.motion_recording.trace_add("write", lambda *_: self._update_controls())
        self.motion_references.trace_add("write", lambda *_: self._update_controls())
        self.firmware_project.trace_add("write", lambda *_: self._firmware_selection_changed())
        self.serial_port.trace_add("write", lambda *_: self._update_controls())
        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.after(100, self._drain_log_queue)
        self.after(100, self._drain_serial_sensor_events)
        self.after(100, self._poll_ble_dashboard)
        self.after(1000, self._poll_serial_ports)
        self.after(25, self._drain_background_tasks)

    def _drain_background_tasks(self) -> None:
        self.background_tasks.drain()
        self.after(25, self._drain_background_tasks)

    # Window and tabs

    def _build_connections_tab(self, page):
        self.workflow.build_connections(page)

    def _build_advanced_tools_tab(self, page):
        self.workflow.build_advanced(page)

    def _build_activity_panel(self) -> None:
        """Build the shared process log and stop controls."""
        panel = ttk.Frame(self.main_panes, style="Card.TFrame", padding=(10, 8))
        self.main_panes.add(panel, minsize=105, stretch="never")
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(1, weight=1)

        heading = ttk.Frame(panel, style="Card.TFrame")
        heading.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))
        heading.columnconfigure(0, weight=1)
        ttk.Label(heading, text="Activity", style="CardTitle.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Button(heading, text="Clear", command=self._clear_log).grid(
            row=0, column=1, padx=(8, 0)
        )
        ttk.Button(heading, text="Open logs", command=self._open_activity_logs).grid(
            row=0, column=2, padx=(8, 0)
        )
        self.stop_button = ttk.Button(
            heading,
            text="Stop active program",
            style="Danger.TButton",
            command=self.stop_program,
            state="disabled",
        )
        self.stop_button.grid(row=0, column=3, padx=(8, 0))

        self.log = tk.Text(
            panel,
            height=12,
            wrap="word",
            state="disabled",
            bg=CONSOLE,
            fg="#d7e0ef",
            insertbackground="white",
            relief="flat",
            font=("Cascadia Mono", 9),
            padx=10,
            pady=8,
        )
        scrollbar = ttk.Scrollbar(panel, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scrollbar.set)
        self.log.grid(row=1, column=0, sticky="nsew")
        scrollbar.grid(row=1, column=1, sticky="ns")
        self._append_log("AURORA Control Center ready.\n")
        if self.session.preference_error:
            self._append_log(self.session.preference_error + "\n")

    # Simulation actions

    def _update_controls(self) -> None:
        """Enable actions only when their files, tools, and state are ready."""
        if not hasattr(self, "interactive_button"):
            return
        active_processes = self._active_processes()
        running = bool(active_processes) or self._ble_handoff_pending
        non_preview_running = self._ble_handoff_pending or any(
            process.kind != "preview" for process in active_processes
        )
        interactive_ready = (
            INTERACTIVE_SIMULATION_SCRIPT.is_file() and self.simulation_python is not None
        )
        fusion_ready = interactive_ready
        keyboard_state = "disabled" if non_preview_running or not interactive_ready else "normal"
        self.interactive_button.configure(state=keyboard_state)
        for button in getattr(self, "robot_demo_buttons", ()):
            button.configure(state=keyboard_state)
        live_state = "disabled" if running or not fusion_ready else "normal"
        self.fusion_button.configure(state=live_state)
        self.tracking_button.configure(state=live_state)
        if hasattr(self, "replay_button"):
            self.replay_button.configure(
                state="normal"
                if fusion_ready and (not running or self._idle_cup_session())
                else "disabled"
            )
        camera_preview_running = any(
            process.key == "preview:record_oak_pose.py"
            for process in self._active_processes("preview")
        )
        camera_blocked = any(
            process.kind != "preview" and process.name != "Interactive task simulator"
            for process in active_processes
        )
        self.camera_monitor_button.configure(
            state="disabled" if camera_preview_running or camera_blocked else "normal"
        )
        recording_selected = bool(self.motion_recording.get().strip())
        motion_ai_ready = (
            MOVEMENT_RECOGNITION_SCRIPT.is_file()
            and self.movement_model_path.is_file()
            and self.movement_ai_ready
        )
        self.analyze_motion_button.configure(
            state="disabled"
            if running
            or not recording_selected
            or not motion_ai_ready
            or not project_path(self.motion_references.get()).is_dir()
            else "normal"
        )
        self.motion_ai_status.set(
            "Stop the active program before profile analysis."
            if running
            else "Choose a movement-profile recording first."
            if not recording_selected
            else "Profile analysis needs ONNX Runtime and a valid model; see Setup and checks."
            if not motion_ai_ready
            else "Choose a folder containing reference movement profiles."
            if not project_path(self.motion_references.get()).is_dir()
            else "Ready for movement-profile comparison. These scores do not measure anatomical accuracy."
        )
        pose_playback_ready = POSE_RECORDING_SCRIPT.is_file() and self.simulation_python is not None
        self.pose_playback_button.configure(
            state="disabled"
            if running or not recording_selected or not pose_playback_ready
            else "normal"
        )
        selected_sources = [
            filename for filename, variable in self.recording_sources.items() if variable.get()
        ]
        available_recorders = {path.name for path in self.recording_programs.values()}
        recording_ready = bool(selected_sources) and all(
            filename in available_recorders for filename in selected_sources
        )
        self.record_button.configure(
            state="disabled" if running or not recording_ready else "normal"
        )
        self.stop_recordings_button.configure(
            state="normal" if self._active_processes("recording") else "disabled"
        )
        selected_program = self.recording_programs.get(self.recording_program.get())
        selected_preview = (
            selected_program is not None and selected_program.name in RECORDER_DETAILS
        )
        active_preview_keys = {process.key for process in self._active_processes("preview")}
        selected_preview_running = bool(
            selected_program and f"preview:{selected_program.name}" in active_preview_keys
        )
        self.recording_preview_button.configure(
            state="disabled"
            if non_preview_running or selected_preview_running or not selected_preview
            else "normal"
        )
        self.single_record_button.configure(
            state="disabled" if running or selected_program is None else "normal"
        )
        firmware = self.firmware_projects.get(self.firmware_project.get())
        firmware_ready = firmware is not None and resolve_firmware_tool(firmware) is not None
        port = self.serial_port.get().strip()
        firmware_busy = self._ble_handoff_pending or any(
            item.key != ROBOT_MONITOR_KEY for item in active_processes
        )
        monitor_uses_port = any(
            item.key == ROBOT_MONITOR_KEY and item.usb_port.casefold() == port.casefold()
            for item in active_processes
        )
        self.build_button.configure(state="disabled" if firmware_busy or not firmware_ready else "normal")
        self.flash_button.configure(
            state="disabled" if firmware_busy or monitor_uses_port or not firmware_ready or not port else "normal"
        )
        self._update_robot_monitor_controls(active_processes)
        ble_monitor_running = self.ble_reader is not None and self.ble_reader.thread.is_alive()
        stop_text = "Stop all programs" if len(active_processes) > 1 else "Stop active program"
        if not active_processes and ble_monitor_running:
            stop_text = "Stop BLE monitor"
        self.stop_button.configure(
            text=stop_text, state="normal" if running or ble_monitor_running else "disabled",
        )
        self._update_cup_controls()
        self.workflow.update_controls()
        if hasattr(self, "control_readiness"):
            self.control_readiness.set(
                "Cup session connected. Replay a saved trial, or Finish subject before starting another control session."
                if self._idle_cup_session()
                else "Stop the active program before starting another control session."
                if non_preview_running
                else "Ready: open live setup and complete calibration, or start keyboard control."
                if interactive_ready
                else "Control needs the simulation packages. Run Setup, then Refresh status under Instructions."
            )

    # UI helpers

    def _set_status(self, text: str, state: str) -> None:
        """Set the global status message and its severity color."""
        self.status.set(text)
        colors = {
            "ready": ("#e8f5ee", SUCCESS),
            "running": ("#eef2ff", ACCENT),
            "warning": ("#fff4e5", WARNING),
            "error": ("#ffebe9", ERROR),
        }
        background, foreground = colors.get(state, colors["ready"])
        self.status_label.configure(bg=background, fg=foreground)

    def _display_command(self, command: list[str]) -> str:
        """Return a readable command with repository-relative paths."""
        displayed: list[str] = []
        python_paths = {Path(sys.executable)}
        if self.simulation_python is not None:
            python_paths.add(self.simulation_python)
        for argument in command:
            if Path(argument) in python_paths:
                displayed.append("python")
                continue
            try:
                path = Path(argument)
                if path.is_absolute() and path.exists():
                    displayed.append(display_path(path))
                    continue
            except OSError:
                pass
            displayed.append(argument)
        return subprocess.list2cmdline(displayed)

    def _append_log(self, value: str) -> None:
        """Append portable output while keeping the Activity log bounded."""
        follow_tail = self.log.yview()[1] >= 0.999
        cleaned = value.replace(str(REPOSITORY_ROOT), ".")
        self.log.configure(state="normal")
        self.log.insert("end", cleaned)
        line_count = int(self.log.index("end-1c").split(".")[0])
        if line_count > 2000:
            self.log.delete("1.0", f"{line_count - 1800}.0")
        if follow_tail:
            self.log.see("end")
        self.log.configure(state="disabled")

    def _open_activity_logs(self) -> None:
        path = REPOSITORY_ROOT / "outputs" / "logs"
        try:
            path.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            messagebox.showerror("Could not open logs", str(error))
            return
        self._open_existing(path)

    def _clear_log(self) -> None:
        """Remove all text from the Activity log."""
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _open_existing(self, path: Path) -> None:
        """Open an existing local file or directory with error reporting."""
        if not path.exists():
            messagebox.showerror("Path not found", f"Path not found:\n{path}")
            return
        try:
            open_path(path)
        except OSError as error:
            messagebox.showerror("Could not open path", str(error))

    def close(self) -> None:
        """Stop active work when allowed, then close the application."""
        if not self._close_processes():
            return
        ble_stopped = self._stop_ble_dashboard()
        serial_stopped = self._stop_serial_dashboard()
        if not ble_stopped or not serial_stopped:
            deadline = getattr(self, "_sensor_close_deadline", time.monotonic() + 15)
            self._sensor_close_deadline = deadline
            if time.monotonic() < deadline:
                self._set_status("Closing sensor connections...", "running")
                self.after(50, self.close)
            else:
                self._set_status("Sensor shutdown timed out; retry Close", "error")
                self._sensor_close_deadline = time.monotonic() + 15
            return
        self.background_tasks.close()
        try:
            self.session.save()
        except OSError as error:
            self._append_log(f"Could not save preferences: {error}\n")
        self.session.close()
        if self.imu_monitor is not None and self.imu_monitor.exists:
            self.imu_monitor.close()
        for callback in self.window.tk.call("after", "info"):
            self.window.tk.call("after", "cancel", callback)
        self.window.destroy()


# Entry point


def main() -> None:
    """Create the top-level window and run the Tk event loop."""
    argparse.ArgumentParser(description=__doc__).parse_args()
    window = tk.Tk()
    window.title("AURORA Control Center")
    window.geometry("1000x720")
    window.minsize(800, 620)
    ProjectGui(window)
    window.mainloop()


if __name__ == "__main__":
    main()
