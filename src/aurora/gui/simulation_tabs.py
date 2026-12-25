# Majd, Christian
"""Simulation setup and live-control launchers."""

from __future__ import annotations

from datetime import datetime
from tkinter import BooleanVar, StringVar, filedialog, messagebox, ttk

from aurora.gui.motion_tools import MotionToolsMixin
from aurora.gui.project_support import (
    INTERACTIVE_SIMULATION_SCRIPT,
    project_path,
)
from aurora.recording.common import STOP_COMMAND
from aurora.simulation.dmp.table_settings import DIMENSIONS, validate_table


class SimulationTabsMixin(MotionToolsMixin):
    """Build and run simulation and motion-analysis tools."""

    def _build_simulation_tab(self, tab: ttk.Frame) -> None:
        """Populate keyboard and live-sensor controls for the interactive simulator."""
        tab.columnconfigure(0, weight=1)
        self._heading(
            tab,
            "AURORA simulation",
            "Use keyboard control, live sensors, or recordings to drive the PyBullet arm.",
        )

        interactive = self._card(
            tab,
            2,
            "Keyboard simulation",
            "Rotate all five arm joints freely in simulation. Table clearance checks and finger limits still apply.",
        )
        self.interactive_button = ttk.Button(
            interactive,
            text="Start with keyboard",
            style="Accent.TButton",
            command=self.start_interactive_simulation,
        )
        self.interactive_button.grid(row=2, column=0, sticky="w")
        ttk.Checkbutton(
            interactive,
            text="Motor physics: gravity and actuator speed limits (slower than a person)",
            variable=self.dynamic_simulation,
            style="Card.TCheckbutton",
        ).grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Checkbutton(
            interactive,
            text="Save torque CSV under the selected output / derived / simulation",
            variable=self.save_simulation_torque,
            style="Card.TCheckbutton",
        ).grid(row=4, column=0, sticky="w", pady=(4, 0))
        ttk.Checkbutton(
            interactive,
            text="Save physics telemetry under the selected output / derived / simulation",
            variable=self.save_simulation_telemetry,
            style="Card.TCheckbutton",
        ).grid(row=6, column=0, sticky="w", pady=(4, 0))

        table_settings = ttk.Frame(interactive, style="Card.TFrame")
        table_settings.grid(row=5, column=0, sticky="w", pady=(8, 0))
        for column, (key, label) in enumerate(zip(
            DIMENSIONS, ("Width", "Depth", "Height", "Shoulder to rear edge"), strict=True
        )):
            ttk.Label(table_settings, text=label + " (cm)", style="Card.TLabel").grid(
                row=0, column=column, sticky="w", padx=(0, 10)
            )
            ttk.Entry(table_settings, textvariable=getattr(self, f"table_{key}_cm"), width=8).grid(
                row=1, column=column, sticky="w"
            )
        ttk.Button(table_settings, text="Reset lab", command=self._reset_lab).grid(
            row=1, column=4, padx=4
        )

        fusion = self._card(
            tab,
            4,
            "Live sensor simulation",
            "1. Connect and open setup. Movement stays paused.\n"
            "2. Sit upright. Upper arm relaxed, elbow about 90°, open hand at marker 1, thumb up.\n"
            "3. Follow the mounting movements, relaxed EMG and firm grip in the setup window.\n"
            "4. Return the open hand to marker 1 and press Start control.",
        )
        fusion_settings = ttk.Frame(fusion, style="Card.TFrame")
        fusion_settings.grid(row=5, column=0, sticky="ew", pady=(8, 0))
        fusion_settings.columnconfigure(0, weight=1)
        ttk.Label(fusion_settings, text="BLE device name", style="Card.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Entry(fusion_settings, textvariable=self.recording_ble_device, state="readonly").grid(
            row=1, column=0, sticky="ew", pady=(4, 0)
        )
        ttk.Button(fusion_settings, text="Change", command=self._edit_ble_device).grid(
            row=1, column=1, padx=(8, 0)
        )
        ttk.Label(fusion_settings, text="Camera correction (0–1)", style="Card.TLabel").grid(
            row=0, column=2, sticky="w", padx=(12, 0)
        )
        ttk.Entry(fusion_settings, textvariable=self.fusion_camera_weight, width=10).grid(
            row=1, column=2, padx=(12, 0), pady=(4, 0)
        )
        ttk.Label(fusion_settings, text="Tracked arm", style="Card.TLabel").grid(
            row=0, column=3, sticky="w", padx=(12, 0)
        )
        self.workflow.bind_context(
            ttk.Combobox(
                fusion_settings,
                textvariable=self.recording_camera_side,
                values=("left", "right"),
                state="readonly",
                width=9,
            )
        ).grid(row=1, column=3, padx=(12, 0), pady=(4, 0))
        ttk.Label(fusion_settings, text="Grip source", style="Card.TLabel").grid(
            row=2, column=0, sticky="w", pady=(8, 0)
        )
        ttk.Combobox(
            fusion_settings,
            textvariable=self.fusion_grip_source,
            values=("Camera", "EMG", "Auto"),
            state="readonly",
            width=14,
        ).grid(row=3, column=0, sticky="w", pady=(4, 0))
        ttk.Label(
            fusion_settings,
            text="EMG: follow relaxed muscle and firm grip in the live setup window.",
            style="Card.TLabel",
        ).grid(row=3, column=1, columnspan=3, sticky="w", padx=(12, 0))

        for column, label, variable in (
            (0, "Upper-arm twist axis", self.fusion_shoulder_twist_axis),
            (2, "Forearm twist axis", self.fusion_wrist_twist_axis),
        ):
            ttk.Label(fusion_settings, text=label, style="Card.TLabel").grid(
                row=4, column=column, sticky="w", pady=(8, 0)
            )
            ttk.Combobox(
                fusion_settings,
                textvariable=variable,
                values=("x", "y", "z", "-x", "-y", "-z"),
                state="readonly",
                width=14,
            ).grid(row=5, column=column, sticky="w", pady=(4, 0))
        ttk.Label(
            fusion_settings,
            text="0x6B on upper arm, 0x6A on forearm. Stereo setup fits the mounting axes. "
            "Without depth, these axis settings are required for diagnostic control.",
            style="Card.TLabel",
        ).grid(row=6, column=0, columnspan=4, sticky="w", pady=(6, 0))

        fusion_actions = ttk.Frame(fusion, style="Card.TFrame")
        fusion_actions.grid(row=2, column=0, sticky="w")
        self.fusion_button = ttk.Button(
            fusion_actions,
            text="1. Connect + open live setup",
            style="Accent.TButton",
            command=self.start_live_control,
        )
        self.fusion_button.pack(side="left", padx=(0, 8))
        ttk.Label(fusion_actions, text="Subject ID", style="Card.TLabel").pack(side="left")
        self.workflow.bind_context(
            ttk.Entry(fusion_actions, textvariable=self.recording_subject, width=12)
        ).pack(side="left", padx=6)
        tracking_actions = ttk.Frame(fusion, style="Card.TFrame")
        tracking_actions.grid(row=3, column=0, sticky="w", pady=(8, 0))
        self.tracking_button = ttk.Button(
            tracking_actions,
            text="Run guided tracking check",
            command=lambda: self.start_live_control(tracking=True),
        )
        self.tracking_button.pack(side="left", padx=(0, 8))
        ttk.Button(
            tracking_actions,
            text="Open tracking reports",
            command=lambda: self._open_existing(self._tracking_report_root()),
        ).pack(side="left")
        ttk.Button(
            fusion_settings,
            text="Open live BLE graphs",
            command=lambda: self.start_sensor_preview("record_ble_sensors.py"),
        ).grid(row=7, column=0, sticky="w", pady=(10, 0))
        ttk.Button(
            fusion_settings,
            text="Open camera monitor",
            command=self.open_camera_monitor,
        ).grid(row=7, column=1, sticky="w", padx=8, pady=(10, 0))
        ttk.Checkbutton(
            fusion_settings,
            text="Use stereo depth",
            variable=self.fusion_depth,
            style="Card.TCheckbutton",
        ).grid(row=7, column=2, sticky="w", pady=(10, 0))
        self.emg_model_label = ttk.Label(
            fusion_settings, text="EMG model: calibrated amplitude (default)", style="Card.TLabel"
        )
        self.emg_model_label.grid(row=8, column=0, columnspan=4, sticky="w", pady=(10, 0))
        ttk.Button(
            fusion_settings, text="Select reviewed EMG model", command=self._select_emg_model
        ).grid(row=9, column=0, columnspan=2, sticky="w", pady=6)
        ttk.Button(
            fusion_settings, text="Use calibrated amplitude", command=self._use_amplitude_emg
        ).grid(row=9, column=2, columnspan=2, sticky="w", pady=6)

        replay = self._card(
            tab,
            3,
            "Replay a cup trial",
            "Use saved camera observations, IMU and EMG. The simulator can replay trials without video or connected sensors.",
        )
        actions = ttk.Frame(replay, style="Card.TFrame")
        actions.grid(row=2, column=0, sticky="w")
        self.replay_button = ttk.Button(
            actions,
            text="Replay a recorded cup trial (no sensors)",
            command=self.start_recorded_control,
        )
        self.replay_button.pack(side="left", padx=(0, 8))
        ttk.Button(actions, text="Browse recordings", command=self._open_review_library).pack(
            side="left"
        )
        ttk.Button(
            actions, text="DMP tools", command=lambda: self.workflow.open_advanced("trajectory")
        ).pack(side="left", padx=8)
        replay_options = ttk.Frame(replay, style="Card.TFrame")
        replay_options.grid(row=3, column=0, sticky="w", pady=(8, 0))
        ttk.Label(replay_options, text="Grip source (also used live)", style="Card.TLabel").pack(
            side="left", padx=(0, 8)
        )
        self.workflow.bind_context(
            ttk.Combobox(
                replay_options,
                textvariable=self.fusion_grip_source,
                values=("EMG", "Camera", "Auto"),
                state="readonly",
                width=10,
            )
        ).pack(side="left")
        advanced_live = BooleanVar(value=False)
        ttk.Checkbutton(
            fusion,
            text="Live settings (arm, grip source, mounting axes and camera)",
            variable=advanced_live,
            command=lambda: (
                fusion_settings.grid() if advanced_live.get() else fusion_settings.grid_remove()
            ),
            style="Card.TCheckbutton",
        ).grid(row=4, column=0, sticky="w", pady=(10, 0))
        fusion_settings.grid_remove()
        self.control_readiness = StringVar(self, value="Checking control capabilities...")
        ttk.Label(
            tab, textvariable=self.control_readiness, wraplength=820, style="PageSub.TLabel"
        ).grid(row=6, column=0, sticky="w", pady=8)

    def start_recorded_control(self, trial=None) -> None:
        if self.simulation_python is None:
            messagebox.showerror("Environment missing", "Run project setup first.")
            return
        trial = (
            trial
            or (str(self.session.selected_trial) if self.session.selected_trial else None)
            or filedialog.askopenfilename(
                title="Choose trial.json from a recorded cup trial",
                initialdir=project_path(self.recordings_root.get() or self.recording_output.get()),
                filetypes=(("Trial metadata", "trial.json"),),
            )
        )
        if not trial:
            return
        table_arguments = self._table_arguments()
        if table_arguments is None:
            return
        command = [
            str(self.simulation_python),
            "-u",
            str(INTERACTIVE_SIMULATION_SCRIPT),
            "--replay",
            trial,
            "--grip-source",
            self.fusion_grip_source.get().lower(),
            "--mode",
            "dynamic" if self.dynamic_simulation.get() else "kinematic",
            "--camera-weight",
            self.fusion_camera_weight.get(),
            *table_arguments,
        ]
        self._start_program(
            "Recorded live control",
            "simulation",
            command,
            stop_input=STOP_COMMAND,
            parallel=self._idle_cup_session(),
        )

    def start_interactive_simulation(self, *, demo: str | None = None) -> None:
        """Launch the full AURORA task simulator in the managed environment."""
        if self.simulation_python is None:
            messagebox.showerror(
                "Simulation environment missing",
                "Run Setup.bat (Windows) or Setup.command (macOS/Linux), then refresh Info.",
            )
            return
        command = [str(self.simulation_python), "-u", str(INTERACTIVE_SIMULATION_SCRIPT)]
        title = "Interactive task simulator"
        if demo == "cup":
            command = [str(self.simulation_python), "-u", "-m", "aurora.simulation.dmp.v11", "--live", "--once"]
            layout = SimulationTabsMixin._table_arguments(self, v11=True)
            if layout is None:
                return
            command += layout
            title = "V11 cup transfer"
        elif demo == "checks":
            command = [str(self.simulation_python), "-u", "-m", "aurora.gui.v11_lab"]
            title = "V11 offline checks"
        elif demo:
            command += ["--demo", demo]
            title = "Wave and grip demo"
        else:
            table_arguments = SimulationTabsMixin._table_arguments(self)
            if table_arguments is None:
                return
            command += table_arguments
            command += ["--mode", "dynamic" if self.dynamic_simulation.get() else "kinematic"]
            command += SimulationTabsMixin._simulation_output_arguments(self)
        self._start_program(
            title,
            "simulation",
            command,
            parallel=all(process.kind == "preview" for process in self._active_processes()),
            stop_input=STOP_COMMAND,
        )

    def start_live_control(self, *, tracking=False) -> None:
        """Launch the interactive task scene under camera and available-IMU control."""
        if self.simulation_python is None:
            messagebox.showerror(
                "Simulation environment missing",
                "Run Setup.bat (Windows) or Setup.command (macOS/Linux), then refresh Info.",
            )
            return
        device = self.recording_ble_device.get().strip()
        if not device:
            messagebox.showerror("BLE device required", "Enter the ESP32 BLE device name first.")
            return
        table_arguments = SimulationTabsMixin._table_arguments(self)
        if table_arguments is None:
            return
        try:
            weight = float(self.fusion_camera_weight.get().strip())
            if not 0.0 <= weight <= 1.0:
                raise ValueError("Camera correction must be 0 to 1.")
        except ValueError as error:
            messagebox.showerror("Invalid fusion settings", str(error))
            return
        camera_preview = self.processes.get("preview:record_oak_pose.py")
        if camera_preview is not None and camera_preview.process.poll() is None:
            messagebox.showinfo(
                "Camera already in use",
                "Close the standalone camera monitor before starting live control. "
                "The interactive simulator opens its own camera monitor.",
            )
            return
        ble_preview = self.processes.get("preview:record_ble_sensors.py")
        if ble_preview is not None and ble_preview.process.poll() is None:
            messagebox.showinfo(
                "BLE device already in use",
                "Close the standalone BLE monitor before starting live control. "
                "The simulator opens its own sensor monitor.",
            )
            return
        if self.imu_monitor is not None and self.imu_monitor.exists:
            self.imu_monitor.close()
            self.imu_monitor = None
        command = [
            str(self.simulation_python),
            "-u",
            str(INTERACTIVE_SIMULATION_SCRIPT),
            "--mode",
            "dynamic" if self.dynamic_simulation.get() else "kinematic",
            "--control",
            "camera-imu",
            "--transport",
            "ble",
            "--device",
            device,
            "--side",
            self.recording_camera_side.get(),
            "--subject",
            self.recording_subject.get().strip() or "diagnostic",
            "--output-root",
            str(project_path(self.recording_output.get()).resolve()),
            "--camera-weight",
            str(weight),
            "--grip-source",
            self.fusion_grip_source.get().lower(),
            f"--shoulder-twist-axis={self.fusion_shoulder_twist_axis.get()}",
            f"--wrist-twist-axis={self.fusion_wrist_twist_axis.get()}",
        ]
        command += table_arguments
        if self.fusion_depth.get() or tracking:
            command.append("--depth")
        if getattr(self, "emg_model_path", None) is not None:
            if self.fusion_grip_source.get().lower() != "emg":
                messagebox.showerror(
                    "EMG source required", "Choose EMG grip or use calibrated amplitude."
                )
                return
            command += ["--emg-model", str(self.emg_model_path)]
        if tracking:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            command += ["--tracking-check", str(self._tracking_report_root() / stamp)]
        command += SimulationTabsMixin._simulation_output_arguments(self)
        self._start_program(
            "Live tracking check" if tracking else "Interactive live sensor control",
            "simulation",
            command,
            stop_input=STOP_COMMAND,
        )

    def _tracking_report_root(self):
        return project_path(self.recording_output.get()) / "derived" / "tracking_checks"

    def _simulation_output_arguments(self):
        arguments = []
        if self.dynamic_simulation.get():
            root = project_path(self.recording_output.get()) / "derived" / "simulation"
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            for enabled, option, name in (
                (self.save_simulation_torque, "--torque-out", f"torque_{stamp}.csv"),
                (self.save_simulation_telemetry, "--telemetry-out", f"telemetry_{stamp}.jsonl"),
            ):
                if enabled.get():
                    arguments += [option, str(root / name)]
        return arguments

    def _reset_lab(self):
        for key, dim in DIMENSIONS.items():
            getattr(self, f"table_{key}_cm").set(str(dim.default))

    def _table_values(self):
        try:
            values = []
            for name, dim in DIMENSIONS.items():
                variable = getattr(self, f"table_{name}_cm", None)
                values.append(float(variable.get()) if variable is not None else dim.default)
            validate_table(values)
            return tuple(values)
        except ValueError as error:
            messagebox.showerror("Invalid table size", str(error))
            return None

    def _table_arguments(self, *, v11=False) -> list[str] | None:
        table = SimulationTabsMixin._table_values(self)
        if table is None:
            return None
        arguments = []
        for (name, dim), value in zip(DIMENSIONS.items(), table, strict=True):
            if v11 and value == dim.default:
                continue
            flag = "--" + name if v11 else f"--table-{name}-cm"
            arguments += [flag, str(int(value)) if value == int(value) else str(value)]
        return arguments
