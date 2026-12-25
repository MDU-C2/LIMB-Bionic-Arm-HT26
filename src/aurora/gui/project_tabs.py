# Majd, Christian
"""Firmware tooling and project-status pages for the AURORA GUI."""

from __future__ import annotations

import sys
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, ttk

from aurora.gui.project_support import (
    CARD,
    INK,
    INTERACTIVE_SIMULATION_SCRIPT,
    MOVEMENT_RECOGNITION_SCRIPT,
    console_python,
    discover_firmware_projects,
    display_path,
    environment_name,
    find_simulation_python,
    firmware_command,
    resolve_firmware_tool,
)
from aurora.gui.project_support import has_python_dependencies as _has_python_dependencies
from aurora.gui.serial_monitor_window import CONNECTED, SerialMonitorWindow
from aurora.gui.tool_catalog import LIVE_ROBOT_TOOLS
from aurora.paths import RESOURCE_DIRECTORY
from aurora.recording.common import STOP_COMMAND
from aurora.robot.can_protocol import MOTOR_AXES

ROBOT_MONITOR_KEY = "robot-serial-monitor"
CAN_MAINTENANCE_TOOLS = frozenset({"robot_can_start", "robot_can_restart"})
ROBOT_MONITOR_COMPATIBLE_TOOLS = LIVE_ROBOT_TOOLS | {"robot_can_status", "robot_can_feedback"}


class ProjectTabsMixin:
    """Build robot/tooling pages and summarize repository readiness."""

    def _save_orin_fields(self):
        self._orin_save_id = None
        try:
            self.session.save()
        except OSError:
            self._append_log("Could not save Orin login on this PC.\n")

    def _orin_fields_changed(self, *_):
        if self._orin_save_id is not None:
            self.after_cancel(self._orin_save_id)
        if not self.robot_orin_host.get().strip() or not self.robot_orin_password.get():
            self._save_orin_fields()
        else:
            self._orin_save_id = self.after(350, self._save_orin_fields)

    def _open_robot_camera_tool(self, key: str) -> None:
        self.workflow.show_tool(key, {
            "host": self.robot_orin_host.get().strip(),
            "channel": self.robot_can_interface.get().strip(),
        })

    def _build_robot_control_tab(self, tab: ttk.Frame) -> None:
        tab.columnconfigure(0, weight=1)
        self._heading(
            tab,
            "LIMB arm",
            "Check CAN feedback, then open the AURORA motor panel.",
        )
        setup, self._show_robot_setup = self._robot_details(tab, 4, "setup and diagnostics")
        demos, _ = self._robot_details(tab, 6, "demos")
        demo = self._card(
            demos,
            0,
            "Simulator demos",
            "V11 and keyboard use the table set in Simulation. The gesture demo and offline checks use the default lab. In V11, Space pauses, R restarts and Q exits. Simulation only.",
        )
        demo_actions = ttk.Frame(demo, style="Card.TFrame")
        demo_actions.grid(row=2, column=0, sticky="w")
        self.robot_demo_buttons = (
            ttk.Button(
                demo_actions, text="Cup transfer (V11)", style="Accent.TButton",
                command=lambda: self.start_interactive_simulation(demo="cup"),
            ),
            ttk.Button(
                demo_actions, text="V11 offline checks",
                command=lambda: self.start_interactive_simulation(demo="checks"),
            ),
            ttk.Button(
                demo_actions, text="Wave and grip",
                command=lambda: self.start_interactive_simulation(demo="gesture"),
            ),
            ttk.Button(
                demo_actions, text="Drive with keyboard",
                command=self.start_interactive_simulation,
            ),
        )
        for button in self.robot_demo_buttons:
            button.pack(side="left", padx=(0, 8))
        camera = self._card(
            demos, 1, "Camera demos",
            "Detect the mug at a pickup spot or compare the camera estimate with the simulator.",
        )
        camera_actions = ttk.Frame(camera, style="Card.TFrame")
        camera_actions.grid(row=2, column=0, sticky="w")
        ttk.Button(
            camera_actions, text="Camera mug pickup",
            command=lambda: self._open_robot_camera_tool("mug_pickup"),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            camera_actions, text="Camera arm twin",
            command=lambda: self._open_robot_camera_tool("arm_twin"),
        ).pack(side="left")
        ttk.Button(
            camera_actions, text="Record OAK-D RGB + depth",
            command=lambda: self.workflow.show_tool("record_twin"),
        ).pack(side="left", padx=(8, 0))
        ttk.Button(
            camera_actions, text="Compare OAK-D modes",
            command=lambda: self.workflow.show_tool("benchmark_twin"),
        ).pack(side="left", padx=(8, 0))
        can = self._card(
            tab,
            2,
            "Orin connection",
            "Use Start CAN after an Orin reboot if the interface is down or missing.",
        )
        self.robot_can_interface = self.session.variables["robot_can_channel"]
        self.robot_orin_host = self.session.variables["robot_orin_host"]
        self.robot_orin_password = self.session.orin_password
        self._orin_save_id = None
        if sys.platform == "win32":
            self.robot_orin_password.trace_add("write", self._orin_fields_changed)
            self.robot_orin_host.trace_add("write", self._orin_fields_changed)
        interface = ttk.Frame(can, style="Card.TFrame")
        interface.grid(row=2, column=0, sticky="w")
        ttk.Label(interface, text="Orin SSH host", style="Card.TLabel").pack(side="left")
        ttk.Entry(interface, textvariable=self.robot_orin_host, width=24).pack(
            side="left", padx=(8, 16)
        )
        credentials = ttk.Frame(can, style="Card.TFrame")
        credentials.grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Label(credentials, text="Orin password", style="Card.TLabel").pack(side="left")
        ttk.Entry(credentials, textvariable=self.robot_orin_password, show="*", width=24).pack(
            side="left", padx=8
        )
        deploy = ttk.Frame(can, style="Card.TFrame")
        deploy.grid(row=4, column=0, sticky="w", pady=(10, 0))
        ttk.Button(
            deploy,
            text="Check CAN feedback",
            style="Accent.TButton",
            command=lambda: self._run_robot_tool("robot_can_feedback"),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            deploy,
            text="Check CAN status",
            command=lambda: self._run_robot_tool("robot_can_status"),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            deploy,
            text="Start CAN",
            command=lambda: self._run_robot_tool("robot_can_start"),
        ).pack(side="left", padx=(0, 8))

        service = self._card(
            setup, 0, "CAN maintenance", "Restart the interface or update Orin’s offline kit."
        )
        service_actions = ttk.Frame(service, style="Card.TFrame")
        service_actions.grid(row=2, column=0, sticky="w")
        ttk.Label(service_actions, text="CAN interface", style="Card.TLabel").pack(side="left")
        ttk.Entry(service_actions, textvariable=self.robot_can_interface, width=10).pack(
            side="left", padx=8,
        )
        ttk.Button(
            service_actions,
            text="Restart CAN",
            command=lambda: self._run_robot_tool("robot_can_restart"),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            service_actions,
            text="Elbow echo test (test firmware)",
            command=lambda: self._run_robot_tool("elbow_can"),
        ).pack(side="left")
        kit = ttk.Frame(service, style="Card.TFrame")
        kit.grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Button(
            kit,
            text="Install offline kit on Orin",
            command=lambda: self._run_robot_tool("robot_orin_install"),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            kit,
            text="Export offline Orin kit",
            command=lambda: self.workflow.show_tool(
                "orin_bundle", {"output": "outputs/AURORA-Orin-Offline.zip"}
            ),
        ).pack(side="left")
        ttk.Button(
            kit,
            text="Orin setup guide",
            command=lambda: self._open_existing(RESOURCE_DIRECTORY / "docs/orin.md"),
        ).pack(side="left", padx=8)

        gesture = self._card(
            demos,
            2,
            "Physical demo",
            "Preview the thumbs-up sequence on this PC. Live connects to Orin over SSH and requires compatible ESP32 firmware.",
        )
        gesture_buttons = ttk.Frame(gesture, style="Card.TFrame")
        gesture_buttons.grid(row=2, column=0, sticky="w")
        ttk.Button(
            gesture_buttons, text="Preview thumbs-up",
            command=lambda: self.workflow.launch("robot_demo", {}),
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            gesture_buttons, text="Open live thumbs-up",
            command=lambda: self._run_robot_tool("robot_demo", live=True),
        ).pack(side="left")

        motors = self._card(
            tab,
            3,
            "Motor controls",
            "Jog from the live angle or set your own 0° reference. Use the servo PWM buttons to tension cables.",
        )
        bench = ttk.Frame(motors, style="Card.TFrame")
        bench.grid(row=2, column=0, sticky="w")
        ttk.Button(
            bench,
            text="Open AURORA motor panel",
            style="Accent.TButton",
            command=self._open_live_robot_panel,
        ).pack(side="left", padx=(0, 8))
        ttk.Button(
            bench,
            text="Practise bench controls",
            command=lambda: self.workflow.launch("motor_test", {}),
        ).pack(side="left")
        firmware = ttk.Frame(setup, style="Page.TFrame")
        firmware.grid(row=1, column=0, sticky="ew")
        self._build_robot_tab(firmware)

    def _robot_details(self, tab, row, label):
        body = ttk.Frame(tab, style="Page.TFrame")
        body.columnconfigure(0, weight=1)
        body.grid(row=row + 1, column=0, sticky="ew")
        toggle = ttk.Button(tab)
        toggle.grid(row=row, column=0, sticky="w", pady=(0, 8))

        def show(visible):
            if visible:
                body.grid()
            else:
                body.grid_remove()
            toggle.configure(text=("Hide " if visible else "Show ") + label)

        toggle.configure(command=lambda: show(not body.winfo_manager()))
        show(False)
        return body, show

    def _open_robot_firmware(self):
        self.notebook.select(self.tabs["robot"])
        self._show_robot_setup(True)

    def _run_robot_tool(self, key: str, **settings) -> None:
        self.workflow.launch(key, {
            "host": self.robot_orin_host.get().strip(),
            "channel": self.robot_can_interface.get().strip(),
            **settings,
        })

    def _open_live_robot_panel(self):
        self._run_robot_tool(
            "motor_test", live=True, verified=tuple(MOTOR_AXES), feedback="estimated",
            manual_zero=True,
        )

    def _build_robot_tab(self, tab: ttk.Frame) -> None:
        """Populate firmware build, flash, and serial-monitor controls."""
        tab.columnconfigure(0, weight=1)
        self._heading(
            tab,
            "ESP32 firmware",
            "Build and flash on this PC over USB. Disconnect motor power and match the firmware to the board before flashing.",
        )
        card = self._card(
            tab,
            2,
            "Firmware target",
            "The GUI detects supported projects and serial ports; flashing "
            "always asks for confirmation.",
        )

        ttk.Label(card, text="Project", style="Card.TLabel").grid(row=2, column=0, sticky="w")
        project_row = ttk.Frame(card, style="Card.TFrame")
        project_row.grid(row=3, column=0, sticky="ew", pady=(4, 10))
        project_row.columnconfigure(0, weight=1)
        self.firmware_project_box = ttk.Combobox(
            project_row,
            textvariable=self.firmware_project,
            state="readonly",
        )
        self.firmware_project_box.grid(row=0, column=0, sticky="ew")
        ttk.Button(project_row, text="Refresh", command=self._refresh_firmware).grid(
            row=0, column=1, padx=(8, 0)
        )

        ttk.Label(card, text="Serial port", style="Card.TLabel").grid(row=4, column=0, sticky="w")
        self.port_box = ttk.Combobox(card, textvariable=self.serial_port)
        self.port_box.grid(row=5, column=0, sticky="ew", pady=(4, 12))

        robot_actions = ttk.Frame(card, style="Card.TFrame")
        robot_actions.grid(row=6, column=0, sticky="w")
        self.build_button = ttk.Button(
            robot_actions,
            text="Build",
            style="Accent.TButton",
            command=lambda: self._run_firmware("build"),
        )
        self.build_button.pack(side="left", padx=(0, 8))
        self.flash_button = ttk.Button(
            robot_actions, text="Flash", command=lambda: self._run_firmware("flash")
        )
        self.flash_button.pack(side="left", padx=(0, 8))
        self.monitor_button = ttk.Button(
            robot_actions, text="Serial monitor", command=lambda: self._run_firmware("monitor")
        )
        self.monitor_button.pack(side="left")

        self.firmware_status = ttk.Label(
            tab, text="", style="PageSub.TLabel", wraplength=850, justify="left"
        )
        self.firmware_status.grid(row=3, column=0, sticky="w")

    def _build_info_tab(self, tab: ttk.Frame) -> None:
        """Show the steps for the main workflows and local setup status."""
        tab.columnconfigure(0, weight=1)
        self._heading(
            tab,
            "Instructions",
            "On a new PC, run Setup once. Use Start to reopen the app offline, then choose a workflow below.",
        )
        for row, (title, description, links, guide) in enumerate(
            (
                (
                    "Run the simulator",
                    "Open Simulation and choose Start with keyboard to try the arm without equipment. "
                    "For live input, check BLE and the camera in Sensors, close the previews, then "
                    "follow the mounting, zero and grip prompts in Simulation. Use the guided tracking check to verify how the arm follows.",
                    (("Open Simulation", "simulation"), ("Open Sensors", "connections")),
                    ("Simulation guide", "simulation-guide.md"),
                ),
                (
                    "Bring up the physical arm",
                    "Copy the offline kit to Orin and check CAN status over the local link. "
                    "Use USB on this PC to flash the correct ESP32 board. Start with the elbow echo "
                    "check, then test one verified joint on an isolated bench with a power cutoff.",
                    (("Open Robot", "robot"),),
                    ("Orin and firmware guide", "orin.md"),
                ),
                (
                    "Record or replay a cup trial",
                    "For a new trial, verify the sensor signals, then prepare and calibrate in Record. "
                    "Use Review to choose the recordings folder, inspect a saved trial or send it to Simulation.",
                    (("Open Record", "recording"), ("Open Review", "recordings")),
                    ("Recording guide", "recording-guide.md"),
                ),
            ),
            2,
        ):
            card = self._card(tab, row, title, description)
            actions = ttk.Frame(card, style="Card.TFrame")
            actions.grid(row=2, column=0, sticky="w")
            for label, key in links:
                ttk.Button(
                    actions,
                    text=label,
                    command=lambda key=key: self.notebook.select(self.tabs[key]),
                ).pack(side="left", padx=(0, 8))
            label, filename = guide
            ttk.Button(
                actions,
                text=label,
                command=lambda filename=filename: self._open_existing(
                    RESOURCE_DIRECTORY / "docs" / filename
                ),
            ).pack(side="left")

        info_card = self._card(
            tab,
            5,
            "Setup and troubleshooting",
            "Check local dependencies and look in Activity if a command fails.",
        )
        self.info_text = tk.Text(
            info_card,
            height=9,
            wrap="word",
            state="disabled",
            relief="flat",
            bg=CARD,
            fg=INK,
            font=("Segoe UI", 10),
            padx=4,
            pady=4,
        )
        self.info_text.grid(row=3, column=0, sticky="ew", pady=(8, 0))

        actions = ttk.Frame(info_card, style="Card.TFrame")
        actions.grid(row=2, column=0, sticky="w")
        ttk.Button(actions, text="Refresh status", command=self._refresh_all).pack(
            side="left", padx=(0, 8)
        )
        ttk.Button(
            actions,
            text="Open workflow guide",
            command=self._open_workflow_guide,
        ).pack(side="left", padx=(0, 8))

    def _refresh_firmware(self) -> None:
        """Refresh firmware projects and currently visible serial ports."""
        resolve_firmware_tool.cache_clear()
        previous = self.firmware_project.get()
        self.firmware_projects = discover_firmware_projects()
        values = list(self.firmware_projects)
        self.firmware_project_box.configure(values=values)
        if previous in self.firmware_projects:
            self.firmware_project.set(previous)
        elif values:
            self.firmware_project.set(values[0])
        else:
            self.firmware_project.set("")

        self._firmware_selection_changed()

    def _firmware_selection_changed(self) -> None:
        """Update firmware details after the project selection changes."""
        project = self.firmware_projects.get(self.firmware_project.get())
        if project is None:
            self.firmware_status.configure(
                text="No ESP-IDF firmware project is present under firmware yet."
            )
        else:
            purposes = {
                "high_rate_emg_imu": "Wearable ESP32-C3 · EMG, both IMUs and BLE",
                "robot_shoulder_module": "Shoulder ESP32 · three steppers with estimated angles",
                "robot_elbow_module": "Elbow ESP32-C3 · encoder-free CAN with TWAI diagnostics",
                "robot_hand_motor_module": "Hand ESP32-C3 · fingers and wrist servos",
                "elbow_can_test": "Elbow ESP32-C3 · CAN round trip with motor STEP held idle",
                "elbow_open_loop_test": "Elbow ESP32-C3 · manual motor test with estimated position",
            }
            name = project.directory.name
            purpose = (
                f"{project.directory.parent.name.removeprefix('robot_').removesuffix('_module').capitalize()} · standalone motor pulse test"
                if name == "test"
                else purposes.get(name, name)
            )
            status = (
                f"{project.system} ready"
                if resolve_firmware_tool(project)
                else f"{project.system} tool missing"
            )
            self.firmware_status.configure(
                text=f"{purpose}\n{status} · {display_path(project.directory)}"
            )
        self._update_controls()

    def _update_robot_monitor_controls(self, active_processes) -> None:
        monitor = next((process for process in active_processes if process.key == ROBOT_MONITOR_KEY), None)
        view = self.robot_monitor_window
        self.monitor_button.configure(
            text="Show serial monitor" if view is not None else "Serial monitor",
            state="normal" if monitor or view or self.serial_port.get().strip() else "disabled",
        )
        if view is not None:
            view.set_process(monitor)

    def _toggle_robot_monitor(self) -> None:
        monitor = self.processes.get(ROBOT_MONITOR_KEY)
        if monitor is not None and monitor.process.poll() is None:
            self._stop_processes([monitor])
        else:
            self._start_robot_monitor()

    def _robot_monitor_line(self, line: str) -> None:
        view = self.robot_monitor_window
        view.append(line)
        if connected := CONNECTED.match(line.rstrip()):
            port = connected[1]
            monitor = self.processes.get(ROBOT_MONITOR_KEY)
            if monitor is not None:
                monitor.usb_port = port
            view.port.set(port)
            view.status.set(f"Listening on {port} at 115200 baud")
            self._update_controls()
        elif "Waiting for the USB port to return." in line:
            view.status.set("Waiting for the USB port to return…")

    def _open_robot_monitor(self) -> None:
        view = self.robot_monitor_window
        if view is not None:
            view.show()
            return
        view = SerialMonitorWindow(
            self.window, self.serial_port.get(), self._toggle_robot_monitor, self._open_existing,
        )
        self.robot_monitor_window = view
        view.port_box.configure(values=getattr(self, "_known_serial_ports", ()))
        view.show()
        self._start_robot_monitor()

    def _start_robot_monitor(self) -> None:
        view = self.robot_monitor_window
        port = view.port.get().strip()
        if not port:
            view.status.set("Select a serial port to start monitoring.")
            return
        reader = self.serial_sensor_reader
        if reader.running and reader.port.casefold() == port.casefold():
            view.status.set(f"{port} is already open in the USB sensor monitor.")
            return
        view.start(port)
        python = console_python(Path(sys.executable))
        started = self._start_program(
            f"ESP32 serial monitor ({port})",
            "serial-monitor",
            [str(python), "-u", "-m", "aurora.robot.serial_monitor", "--port", port],
            parallel=True,
            process_key=ROBOT_MONITOR_KEY,
            stop_input=STOP_COMMAND,
            on_line=self._robot_monitor_line,
            on_exit=view.finish,
            usb_port=port,
        )
        if not started:
            view.status.set(f"Could not open {port}. See Activity for status.")
            view.set_process(None)
        self._update_controls()

    def _run_firmware(self, action: str) -> None:
        """Build, flash, or monitor the selected firmware project."""
        if action == "monitor":
            self._open_robot_monitor()
            return
        port = self.serial_port.get().strip()
        if action == "flash" and not port:
            messagebox.showerror("Serial port required", "Select or enter the robot serial port.")
            return
        project = self.firmware_projects.get(self.firmware_project.get())
        if project is None:
            messagebox.showinfo("Firmware unavailable", "No supported firmware project was found.")
            return
        command = firmware_command(project, action, port)
        if command is None:
            messagebox.showerror(
                "Tool unavailable",
                f"The build tool for {project.system} is missing. "
                "Run Setup to install and check the firmware tools, then press Refresh.",
            )
            return

        if action == "flash" and not messagebox.askyesno(
            "Flash robot firmware",
            f"Flash {display_path(project.directory)} to {port}?",
        ):
            return

        target = display_path(project.directory)
        label = f"Firmware {action} · {target}"
        if action == "flash":
            label += f" · {port}"
        self._start_program(
            label,
            "firmware",
            command,
            working_directory=project.directory,
            parallel=all(process.key == ROBOT_MONITOR_KEY for process in self._active_processes()),
            usb_port=port if action == "flash" else "",
        )

    # Project status

    def _refresh_info(self) -> None:
        """Render current dependency, program, and tool availability."""
        simulation_ready = (
            INTERACTIVE_SIMULATION_SCRIPT.is_file() and self.simulation_python is not None
        )
        motion_ai_ready = (
            MOVEMENT_RECOGNITION_SCRIPT.is_file()
            and self.movement_model_path.is_file()
            and self.movement_ai_ready
        )
        active_processes = self._active_processes()
        active = ", ".join(item.name for item in active_processes) or "None"
        lines = [
            f"Simulation: {'Ready' if simulation_ready else 'Missing files or environment'}",
            f"Simulation environment: {environment_name(self.simulation_python)}",
            "NumPy, SciPy, PyBullet, and Pygame: "
            f"{'Ready' if self.simulation_python else 'Missing'}",
            f"Movement AI: {'Ready' if motion_ai_ready else 'Missing model or ONNX Runtime'}",
            f"Recording programs: {len(self.recording_programs)} found",
            f"Firmware projects: {len(self.firmware_projects)} found",
            "Firmware tool: "
            + (
                "Ready"
                if any(
                    resolve_firmware_tool(project) for project in self.firmware_projects.values()
                )
                else "Not installed"
            ),
            f"Active programs: {active}",
        ]
        self.info_text.configure(state="normal")
        self.info_text.delete("1.0", "end")
        self.info_text.insert("1.0", "\n".join(lines))
        self.info_text.configure(state="disabled")

    def _refresh_all(self) -> None:
        """Refresh every discovery-backed area of the launcher."""
        _has_python_dependencies.cache_clear()
        resolve_firmware_tool.cache_clear()
        self._refresh_capabilities()
        self._refresh_recording_programs()
        self._refresh_recording_ports()
        self._refresh_recordings()
        self._refresh_firmware()
        self._refresh_info()
        if self.simulation_python is None and not self._active_processes():
            self._set_status("Simulation environment missing", "warning")
        elif not self._active_processes():
            self._set_status("Ready", "ready")
        self._append_log("Project status refreshed.\n")

    def _refresh_capabilities(self) -> None:
        self.capability_status = "Checking optional capabilities..."

        def check(cancelled):
            python = find_simulation_python()
            movement = bool(
                not cancelled.is_set()
                and _has_python_dependencies(
                    console_python(Path(sys.executable)), ("numpy", "onnxruntime")
                )
            )
            return python, movement

        def ready(result, error):
            if error is not None:
                self.capability_status = f"Capability check failed: {error}"
            else:
                self.simulation_python, self.movement_ai_ready = result
                self.capability_status = (
                    "Simulation ready"
                    if self.simulation_python
                    else "Simulation packages missing; see Setup and checks"
                )
            self._refresh_info()
            self._update_controls()
            if not self._active_processes():
                self._set_status(
                    self.capability_status, "ready" if self.simulation_python else "warning"
                )

        self.background_tasks.submit("capabilities", check, ready)
