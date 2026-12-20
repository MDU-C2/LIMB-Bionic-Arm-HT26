# Majd, Christian
"""Named specialist actions and their typed desktop settings."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

from aurora.paths import RESOURCE_DIRECTORY
from aurora.robot.can_protocol import AXES, MOTOR_AXES
from aurora.sensors.camera.oak_camera import TWIN_MODES
from aurora.simulation.dmp.table_settings import DIMENSIONS


@dataclass(frozen=True)
class Setting:
    key: str
    label: str
    flag: str | None
    default: object = ""
    kind: str = "text"
    choices: tuple = ()
    minimum: float | None = None
    maximum: float | None = None
    replace_existing: bool = False


@dataclass(frozen=True)
class Tool:
    title: str
    module: str
    settings: tuple[Setting, ...] = ()
    requirements: tuple[str, ...] = ("numpy", "scipy")
    description: str = ""
    prefix: tuple[str, ...] = ()
    hardware: bool = False
    script: bool = False


V11_TABLE = tuple(
    Setting(key, dim.label, "--" + key, dim.default, "float", minimum=dim.minimum, maximum=dim.maximum)
    for key, dim in DIMENSIONS.items()
)
TWIN_MODE = Setting("depth_mode", "OAK-D depth mode", "--depth-mode", "balanced", "choice", TWIN_MODES)
DEMO = str(RESOURCE_DIRECTORY / "examples/simulation/demo")
SOURCE = Setting("source", "Recording or trial", "--file", kind="recording")
OUTPUT = Setting("output", "New output folder", "--output", kind="new_directory")
LIVE_ROBOT_TOOLS = frozenset({"motor_test", "robot_demo", "mug_pickup", "arm_twin"})
ORIN_HOST_TOOLS = {
    "elbow_can", "robot_can_status", "robot_can_feedback", "robot_can_restart",
    "robot_can_start", "robot_orin_install",
}
SECONDS = Setting("seconds", "Capture time (seconds)", "--seconds", 8, "float", minimum=0.1)
MODE = Setting(
    "mode",
    "Robot mode",
    "--mode",
    "Direct pose preview",
    "choice",
    ("Direct pose preview", "Motor physics"),
)
SIDE = Setting("side", "Human arm", "--side", "left", "choice", ("left", "right"))
TOOLS = {
    "sensor_learning": Tool(
        "Learn signals and mounting (no hardware)",
        "aurora.gui.sensor_learning",
        (
            SIDE,
            Setting(
                "output",
                "Synthetic signal export root",
                "--output-root",
                "outputs/diagnostics/sensor_learning",
                "output_directory",
            ),
        ),
        ("numpy",),
        "An animated arm, sensor axes and raw/processed plots. Rehearse mounting, EMG and cup cues without devices. Synthetic exports are not participant recordings or proof of tracking accuracy.",
    ),
    "legacy_ble_preview": Tool(
        "Legacy BLE compatibility preview",
        "aurora.recording.record_ble_sensors",
        (
            Setting("device", "BLE device name", "--device", "AURORA"),
            Setting("address", "Optional known BLE address", "--address", kind="text_optional"),
            Setting(
                "streams",
                "Sensor windows",
                "--sensors",
                ("imu", "emg"),
                "multi",
                ("imu", "emg", "piezo"),
            ),
            Setting(
                "format",
                "Known EMG wire format",
                "--emg-format",
                "auto",
                "choice",
                ("auto", "legacy-fixed", "legacy-prefix"),
            ),
            Setting(
                "timeout", "Scan timeout (seconds)", "--scan-timeout", 12, "float", minimum=0.1
            ),
        ),
        ("bleak",),
        "File-free diagnostic windows for earlier firmware, including piezo. Headerless layouts require known firmware. Use Sensors for the current board.",
        prefix=("--preview",),
        hardware=True,
    ),
    "serial_control": Tool(
        "USB live-control diagnostics",
        "aurora.simulation.interactive",
        (
            Setting("port", "USB streaming port", "--port"),
            Setting("baud", "Baud", "--baud", 115200, "int", minimum=1),
            Setting("subject", "Subject ID", "--subject", "diagnostic"),
            SIDE,
            MODE,
            Setting("depth", "Enable stereo depth", "--depth", True, "bool"),
            Setting(
                "weight",
                "Camera correction (0–1)",
                "--camera-weight",
                0.25,
                "float",
                minimum=0,
                maximum=1,
            ),
            Setting(
                "grip", "Grip source", "--grip-source", "emg", "choice", ("emg", "camera", "auto")
            ),
            Setting(
                "upper_axis",
                "Upper-arm axis (without fitted mounting)",
                "--shoulder-twist-axis",
                "y",
                "choice",
                ("x", "y", "z", "-x", "-y", "-z"),
            ),
            Setting(
                "forearm_axis",
                "Forearm axis (without fitted mounting)",
                "--wrist-twist-axis",
                "y",
                "choice",
                ("x", "y", "z", "-x", "-y", "-z"),
            ),
            Setting(
                "output",
                "Optional detailed telemetry (motor physics only)",
                "--telemetry-out",
                kind="save_jsonl_optional",
            ),
        ),
        ("numpy", "scipy", "serial", "pybullet", "pygame", "depthai", "cv2", "mediapipe"),
        "Requires USB-streaming firmware and the camera. Uses the existing configured-axis diagnostic controller: match the reference, then Align and start USB control. Use BLE for guided functional mounting and deliberate grip calibration. Serial diagnostics do not use learned BLE EMG models. Rate and units depend on the firmware.",
        prefix=("--control", "camera-imu", "--transport", "serial"),
        hardware=True,
    ),
    "plot": Tool(
        "Signal plots and image export",
        "aurora.recording.plot_sensor_recording",
        (
            SOURCE,
            Setting(
                "sensor",
                "Signals",
                "--sensor",
                "all",
                "choice",
                ("all", "emg", "imu1", "imu2", "camera"),
            ),
            Setting("spectrum", "Include EMG spectrum", "--spectrum", False, "bool"),
            Setting("save", "Image export (empty opens a window)", "--save", kind="save_optional"),
        ),
        ("numpy", "scipy", "matplotlib"),
        "Plot acquired samples. Spectrum needs continuous, regularly timed EMG. Image export saves a separate PNG.",
    ),
    "process_emg": Tool(
        "Process saved EMG",
        "aurora.recording.emg_processing",
        (
            SOURCE,
            OUTPUT,
            Setting(
                "lowcut", "Band-pass lower frequency (Hz)", "--lowcut", 20, "float", minimum=0.001
            ),
            Setting(
                "highcut",
                "Band-pass upper frequency (Hz)",
                "--highcut",
                450,
                "float",
                minimum=0.001,
            ),
            Setting("notch", "Mains notch frequency (Hz)", "--notch", 50, "float", minimum=0.001),
            Setting("window", "Feature window (ms)", "--window-ms", 200, "float", minimum=0.001),
            Setting("overlap", "Window overlap (ms)", "--overlap-ms", 50, "float", minimum=0),
            Setting(
                "noise",
                "Zero-crossing/slope noise threshold (ADC)",
                "--noise-threshold",
                5,
                "float",
                minimum=0,
            ),
            Setting("labels", "Optional guided grip cue file", "--labels", kind="file_optional"),
        ),
        description="Saves filtered CSV, six-feature CSV and processing metadata in a new folder. Raw files stay unchanged. Guided cues are operator events; reviewed labels remain separate.",
    ),
    "bundle": Tool(
        "Export recording bundle",
        "aurora.gui.tool_jobs",
        (
            Setting("source", "Recording file or trial folder", "--source", kind="recording"),
            Setting("output", "New ZIP file", "--output", kind="save_zip"),
        ),
        description="Selecting trial.json exports its entire trial folder and metadata. Choose the subject folder to include separate reference sessions. Other selected files export individually. Includes file hashes. Stop recording before export.",
        prefix=("bundle",),
    ),
    "dmp_play": Tool(
        "Play DMP trajectory",
        "aurora.simulation.trajectory_playback",
        (
            Setting("path", "Trajectory folder", "--path", DEMO, "directory"),
            Setting(
                "source",
                "Preferred angles/rollout",
                "--source",
                "clean",
                "choice",
                ("clean", "raw"),
            ),
            Setting("refit", "Fit from angles instead of saved rollout", "--refit", False, "bool"),
            Setting("loop", "Loop playback", "--loop", False, "bool"),
            Setting(
                "duration_scale",
                "Duration multiplier (0.5 faster, 2 slower)",
                "--duration-scale",
                1,
                "float",
                minimum=0.25,
                maximum=4,
            ),
            Setting("headless", "Validate once without a window", "--headless", False, "bool"),
        ),
        ("numpy", "scipy", "pybullet"),
        "Robot trajectory preview with position/speed limits. The inherited angles-only fit uses a one-second movement. This is separate from motor physics.",
    ),
    "v11_play": Tool(
        "Run V11 DMP cup transfer",
        "aurora.simulation.dmp.v11",
        (
            Setting("live", "Live PyBullet window", "--live", True, "bool"),
            Setting("direct", "Direct demonstration without cup goals", "--direct", False, "bool"),
            *V11_TABLE,
        ),
        ("numpy", "scipy", "pybullet"),
        "V11 simulation only. Space pauses, R restarts and Q exits. Disable live for a single validation run.",
    ),
    "mimic_sim": Tool(
        "Run synthetic Human Mimic",
        "aurora.simulation.mimic_simulation",
        (
            MODE,
            Setting(
                "duration",
                "Synthetic movement duration (seconds)",
                "--duration",
                4,
                "float",
                minimum=0.5,
                maximum=30,
            ),
            Setting("headless", "Validate once without a window", "--headless", False, "bool"),
        ),
        ("numpy", "scipy", "pybullet"),
        "Runs HumanMotionSample through progress tracking, phase-driven DMP, robot mapping and the left-arm PyBullet model. Uses explicit synthetic data, not participant measurements.",
    ),
    "dmp_export": Tool(
        "Fit and export DMP",
        "aurora.gui.tool_jobs",
        (
            Setting("source", "Original angles/trajectory folder", "--source", DEMO, "directory"),
            OUTPUT,
            Setting(
                "preferred", "Preferred angles", "--preferred", "clean", "choice", ("clean", "raw")
            ),
            Setting(
                "saved", "Export existing rollout instead of refitting", "--saved", False, "bool"
            ),
        ),
        description="Reuses the existing DMP fitter. Saves unclipped radians in NPZ and CSV, input hashes and a completion manifest in a new folder.",
        prefix=("dmp",),
    ),
    "dmp_experiment": Tool(
        "Learn and compare DMP",
        "aurora.simulation.dmp.experiment",
        (
            Setting("source", "Example folder or cup trial.json", "--source", DEMO, "recording"),
            OUTPUT,
            Setting("start", "Start in recording (seconds)", "--start", 0, "float", minimum=0),
            Setting("end", "End in recording (seconds; 0 = full)", "--end", 0, "float", minimum=0),
            Setting(
                "sample_hz",
                "Resampling frequency (Hz)",
                "--sample-hz",
                50,
                "float",
                minimum=5,
                maximum=200,
            ),
            Setting(
                "duration_scale",
                "Duration multiplier (0.5 faster, 2 slower)",
                "--duration-scale",
                1,
                "float",
                minimum=0.25,
                maximum=4,
            ),
            Setting("basis", "Basis functions", "--basis", 15, "int", minimum=3, maximum=100),
        ),
        ("numpy", "scipy", "matplotlib"),
        "Start with the bundled example. Later choose a completed cup trial.json and a continuous interval. Saves original/DMP curves, errors, model and a playable trajectory. Cup rotation remains an estimated proxy. Legacy examples assume one second.",
        prefix=("fit",),
    ),
    "dmp_comparison": Tool(
        "Open DMP comparison",
        "aurora.simulation.dmp.comparison",
        (Setting("path", "Completed DMP experiment folder", "--path", kind="directory"),),
        ("numpy", "matplotlib"),
        "Inspect original and DMP curves, phase-aligned errors and half/normal/double duration. Tempo changes in this window do not modify saved results.",
    ),
    "dmp_synthetic": Tool(
        "Create synthetic cup trial for DMP",
        "aurora.simulation.dmp.experiment",
        (OUTPUT,),
        description="Creates a four-second, explicitly synthetic trial with saved IMU packets and camera angle observations. No video, hardware or participant data. Use its trial.json in Learn and compare DMP to rehearse import.",
        prefix=("synthetic",),
    ),
    "joints": Tool(
        "Manual robot joint sliders",
        "aurora.simulation.joint_sliders",
        (
            Setting(
                "step",
                "Visual update interval (seconds)",
                "--step-time",
                1 / 120,
                "float",
                minimum=0.001,
            ),
        ),
        requirements=("numpy", "scipy", "pybullet"),
        description="Direct robot-command preview within joint limits. These sliders are not anatomical measurements or motor physics.",
    ),
    "pose_play": Tool(
        "Play recorded camera pose",
        "aurora.simulation.pose_playback",
        (
            Setting("recording", "Camera pose recording", None, kind="file"),
            Setting("fps", "Playback frames per second", "--fps", 20, "float", minimum=0.001),
            Setting("loop", "Loop playback", "--loop", False, "bool"),
            Setting("headless", "Validate without a window", "--headless", False, "bool"),
        ),
        ("numpy", "scipy", "pybullet"),
        "Maps recorded landmarks to robot commands. This preview does not establish tracking accuracy.",
    ),
    "movement_capture": Tool(
        "Capture camera movement profile",
        "aurora.recording.capture_movement",
        (
            Setting("subject", "Subject ID", "--subject-id", "S01"),
            SIDE,
            Setting(
                "output",
                "Movement capture root",
                "--output",
                "outputs/recordings/movement",
                "output_directory",
            ),
        ),
        ("numpy", "scipy", "depthai", "cv2", "mediapipe"),
        "Requires stereo depth. In the camera window, press Space to start and again to save. Each capture gets a new trial ID.",
        hardware=True,
    ),
    "movement_train": Tool(
        "Train movement-profile GRU",
        "aurora.ml.train_gru",
        (
            Setting(
                "data",
                "Movement profile dataset",
                "--data",
                "outputs/recordings/movement",
                "directory",
            ),
            Setting("epochs", "Epochs", "--epochs", 30, "int", minimum=1, maximum=10000),
            Setting("seed", "Random seed", "--seed", 42, "int", minimum=0, maximum=4294967295),
            OUTPUT,
        ),
        ("numpy", "scipy", "torch", "onnx", "matplotlib"),
        "Requires separate trials from each subject for training and validation. Saves a new run and training manifest. The bundled model is preserved.",
    ),
    "movement_results": Tool(
        "Plot movement training results",
        "aurora.ml.training_plot",
        (
            Setting("training", "Training manifest", None, kind="file"),
            Setting("save", "New plot image", "--save", kind="save_png"),
        ),
        ("numpy", "matplotlib"),
    ),
    "emg_train": Tool(
        "Compare EMG models",
        "aurora.ml.train_emg",
        (
            Setting("data", "Reviewed EMG label folder", "--data", kind="directory"),
            Setting("models", "Models", "--models", ("lda",), "multi", ("lda", "ann", "lstm")),
            Setting(
                "features",
                "Feature sets",
                "--features",
                ("basic", "full"),
                "multi",
                ("basic", "full"),
            ),
            Setting("rate", "EMG sample rate (Hz)", "--rate", 4000, "float", minimum=1),
            Setting("window", "Feature window (ms)", "--window-ms", 200, "float", minimum=1),
            Setting("overlap", "Window overlap (ms)", "--overlap-ms", 50, "float", minimum=0),
            Setting(
                "noise", "Feature noise threshold (ADC)", "--noise-threshold", 5, "float", minimum=0
            ),
            Setting(
                "sequence", "Sequence windows", "--sequence-length", 4, "int", minimum=1, maximum=20
            ),
            Setting(
                "calibration",
                "Separate personal calibration trials",
                "--calibration-trials",
                0,
                "int",
                minimum=0,
            ),
            Setting(
                "epochs", "Epochs (neural models)", "--epochs", 30, "int", minimum=1, maximum=10000
            ),
            Setting("seed", "Random seed", "--seed", 42, "int", minimum=0, maximum=4294967295),
            OUTPUT,
        ),
        ("numpy", "scipy", "matplotlib"),
        "Use reviewed intervals from at least two subjects. LDA runs without neural training packages. ANN/LSTM require optional Torch and ONNX. Each run is separate; selection is explicit.",
    ),
    "emg_results": Tool(
        "Plot EMG evaluation results",
        "aurora.ml.emg_results",
        (
            Setting("training", "Training manifest", "--training", kind="file"),
            Setting("save", "New plot file", "--save", kind="save_png"),
            Setting("show", "Show plot window", "--show", True, "bool"),
        ),
        ("numpy", "matplotlib"),
    ),
    "fusion_synthetic": Tool(
        "Compare fusion methods on synthetic motion",
        "aurora.sensors.fusion_comparison",
        (OUTPUT,),
        ("numpy", "scipy", "matplotlib"),
        "An analytic reference checks software behaviour, not physical anatomical accuracy.",
        prefix=("--synthetic",),
    ),
    "fusion_reference": Tool(
        "Compare fusion against an independent reference",
        "aurora.sensors.fusion_comparison",
        (Setting("file", "Aligned reference CSV", "--file", kind="file"), OUTPUT),
        ("numpy", "scipy", "matplotlib"),
        "Needs the CSV's matching JSON describing an independent reference, common clock and calibrated planar frame.",
    ),
    "preprocess_trial": Tool(
        "Preprocess saved trial",
        "aurora.preprocessing.main",
        (Setting("source", "Trial folder or trial.json", "--trial", kind="recording"), OUTPUT),
        ("matplotlib",),
        "Save offline EMG, IMU and camera analysis from the selected trial.",
    ),
    "offline_fusion": Tool(
        "Fuse preprocessed trial",
        "aurora.preprocessing.fusion.run",
        (
            Setting("source", "Preprocessed trial folder", "--trial", kind="directory"),
            Setting("analysis", "Analysis", "--analysis", "arm", "choice", ("arm", "filters", "grip")),
            Setting("model", "Grip model (optional .pt)", "--model", kind="file_optional"),
            OUTPUT,
        ),
        ("numpy", "scipy"),
        "Arm exports motion for DMP playback. Filters exports fused_state.csv for V11. "
        "Grip combines EMG and hand features. Phase predictions require a trained model and PyTorch. "
        "All analyses run offline.",
    ),
    "benchmark_twin": Tool(
        "Compare OAK-D modes",
        "aurora.robot.twin_benchmark",
        requirements=("cv2", "numpy", "depthai", "onnxruntime"),
        description="Close other camera previews. Keep the arm and camera still for about two minutes. "
                    "Results appear in Activity. Motor power is unnecessary.",
        hardware=True,
    ),
    "record_twin": Tool(
        "Record OAK-D RGB + depth",
        "aurora.robot.oak_twin",
        (OUTPUT, TWIN_MODE),
        ("cv2", "numpy", "depthai"),
        "Choose a new recording folder. Keep the saved video, depth maps and metadata together.",
        hardware=True,
    ),
    "arm_twin": Tool(
        "Camera arm twin",
        "aurora.robot.arm_twin",
        (
            Setting("video", "Robot video or OAK-D video.mp4", "--video", kind="file_optional"),
            TWIN_MODE,
            Setting("tracking_source", "Tracking source", "--tracking-source", "robot", "choice", ("robot", "recording")),
            Setting("log", "Save comparison CSV (optional)", "--log", kind="save_csv_optional"),
            Setting("no_camera", "Preview without camera", "--no-camera", False, "bool"),
            Setting("live", "Connect to the physical arm for playback", "--live", False, "bool"),
            Setting("axis_map", "Joint calibration file (JSON)", "--axis-map", kind="file_optional"),
            Setting("plan", "Taught mug plan (optional)", "--plan", kind="file_optional"),
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--channel", "can0"),
        ),
        ("cv2", "numpy", "mediapipe", "pybullet"),
        "Browse for a video to replay with the simulator. Saved OAK-D video.mp4 loads depth automatically. Leave blank for live tracking. "
        "Physical moves require a calibrated axis map and explicit confirmation.",
        hardware=True,
    ),
    "mug_pickup": Tool(
        "Camera mug pickup",
        "aurora.robot.mug_pickup",
        (
            Setting("camera", "Camera", "--camera", "oak", "choice", ("oak", "webcam")),
            Setting("device_index", "Webcam index", "--device-index", 0, "int", minimum=0),
            Setting("video", "Recorded video (optional)", "--video", kind="file_optional"),
            *V11_TABLE,
            Setting("live", "Run on the physical robot", "--live", False, "bool"),
            Setting("plan", "Calibrated pickup plan (required for live)", "--plan", kind="file_optional"),
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--channel", "can0"),
        ),
        ("cv2", "numpy", "onnxruntime"),
        "Click the mug for fixed V11 playback, or press C to map the table and marker 3 for simulation. Physical mode requires a "
        "calibrated plan, the arm at the taught reference and a clear area. After manual homing, "
        "close Motor controls without enabling motion and use the same host and CAN interface.",
        hardware=True,
    ),
    "robot_demo": Tool(
        "Thumbs-up demo",
        "aurora.robot.robot_demo",
        (
            Setting("live", "Live CAN on Orin", "--live", False, "bool"),
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--channel", "can0"),
        ),
        (),
        "Preview Christian’s sequence, or use live CAN with compatible firmware.",
        hardware=True,
    ),
    "motor_test": Tool(
        "Manual motor test",
        "aurora.robot.motor_test",
        (
            Setting("live", "Live CAN on Orin", "--live", False, "bool"),
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--channel", "can0"),
            Setting(
                "verified",
                "Verified bench axes",
                "--verified",
                (),
                "multi_optional",
                tuple(MOTOR_AXES),
            ),
            Setting(
                "feedback",
                "Firmware feedback",
                "--feedback",
                "estimated",
                "choice",
                ("estimated", "measured"),
            ),
        ),
        (),
        "Enable the connected, verified axes. Use the jog buttons for individual steps or select axes to send entered targets together.",
        hardware=True,
    ),
    "elbow_can": Tool(
        "Check elbow CAN round trip",
        "aurora.robot.orin_connection",
        (
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--interface", "can0"),
            Setting("count", "Probe count", "--count", 10, "int", minimum=1, maximum=100),
        ),
        (),
        "Run after configuring Orin CAN and flashing elbow_can_test over USB. Echo probes do not request motor movement.",
        prefix=("elbow",),
        hardware=True,
    ),
    "robot_can_status": Tool(
        "Check CAN interface",
        "aurora.robot.orin_connection",
        (
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--interface", "can0"),
        ),
        (),
        "Read SocketCAN status and error counters without sending CAN frames.",
        prefix=("status",),
    ),
    "robot_can_restart": Tool(
        "Restart CAN",
        "aurora.robot.orin_connection",
        (
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--interface", "can0"),
        ),
        (),
        "Reload CAN on Orin. Disconnect motor power first. The motor panel reconnects after setup and Serial monitor stays open.",
        prefix=("restart",),
        hardware=True,
    ),
    "robot_can_feedback": Tool(
        "Check CAN feedback",
        "aurora.robot.orin_connection",
        (
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--interface", "can0"),
            Setting("axes", "Axes", "--axes", (), "multi_optional", tuple(AXES)),
        ),
        (),
        "Listen for shoulder and elbow angle reports for three seconds. The check sends no commands.",
        prefix=("feedback",),
    ),
    "robot_can_start": Tool(
        "Start CAN",
        "aurora.robot.orin_connection",
        (
            Setting("host", "Orin SSH host", "--host", kind="text_optional"),
            Setting("channel", "CAN interface", "--interface", "can0"),
        ),
        (),
        "Load the CAN drivers and configure the Jetson AGX Orin Developer Kit CAN0 pins at 1 Mbit/s.",
        prefix=("start",),
        hardware=True,
    ),
    "robot_orin_install": Tool(
        "Install offline kit on Orin",
        "aurora.robot.orin_connection",
        (Setting("host", "Orin SSH host", "--host", kind="text_optional"),),
        (),
        "Copy and verify the current offline kit over SSH in the Orin account's home directory.",
        prefix=("install",),
        hardware=True,
    ),
    "orin_bundle": Tool(
        "Export offline Orin kit",
        "aurora.robot.orin_bundle",
        (Setting("output", "Orin ZIP", "--output", kind="save_zip", replace_existing=True),),
        (),
        "Save the offline kit as a ZIP. Exporting to the same path replaces the previous ZIP.",
        prefix=("--replace",),
    ),
    "dynamics": Tool(
        "Inspect robot dynamics",
        "aurora.simulation.model.dynamics",
        (
            Setting("payload", "Hand payload (kg)", "--payload-kg", 0, "float", minimum=0),
            Setting("inspect", "Include all joints and links", "--inspect", True, "bool"),
        ),
        ("numpy", "scipy", "pybullet"),
        "Prints model dynamics to Activity. Payload is a simulated point mass; it does not change the empty-cup collection task.",
    ),
    "ble_check": Tool(
        "Check BLE discovery",
        "check_ble.py",
        (SECONDS, Setting("name", "Advertised name filter", "--name", "AURORA")),
        ("bleak",),
        "Scans devices. Stop other sensor owners first.",
        hardware=True,
        script=True,
    ),
    "usb_check": Tool(
        "Check USB IMU and EMG delivery",
        "check_dual_imu.py",
        (
            Setting("port", "USB port", "--port"),
            Setting("baud", "Baud", "--baud", 115200, "int", minimum=1),
            SECONDS,
            Setting(
                "minimum", "Required samples per channel", "--min-samples", 5, "int", minimum=1
            ),
            Setting("emg", "Require EMG samples", "--require-emg", True, "bool"),
        ),
        ("serial",),
        hardware=True,
        script=True,
    ),
    "camera_check": Tool(
        "Check camera frame delivery",
        "check_oak_camera.py",
        (
            Setting("width", "Width (pixels)", "--width", 640, "int", minimum=1),
            Setting("height", "Height (pixels)", "--height", 480, "int", minimum=1),
            Setting(
                "frames", "Frames to receive (0 = until closed)", "--frames", 120, "int", minimum=0
            ),
            Setting("headless", "Receive without a preview window", "--headless", False, "bool"),
        ),
        ("depthai", "cv2"),
        hardware=True,
        script=True,
    ),
    "emg_check": Tool(
        "Check EMG rest or grip calibration",
        "check_emg_calibration.py",
        (
            Setting("phase", "Capture phase", "--phase", "rest", "choice", ("rest", "grip")),
            Setting("seconds", "Capture time (seconds)", "--seconds", 6, "float", minimum=4),
            Setting("device", "BLE device name", "--device", "AURORA"),
            Setting("output", "New diagnostic JSON", "--out", kind="save_json"),
        ),
        ("numpy", "scipy", "bleak"),
        "Follow the relaxed baseline and automatic GRIP cues in Activity. No terminal input is required.",
        hardware=True,
        script=True,
    ),
    "replay_check": Tool(
        "Check recorded sensor replay",
        "check_live_replay.py",
        (
            Setting("trial", "Recorded trial folder or manifest", None, kind="recording"),
            Setting("output", "New diagnostic folder", "--out", kind="new_directory"),
        ),
        description="Checks replay consistency without sensors. It does not supply independent tracking ground truth.",
        script=True,
    ),
    "live_check": Tool(
        "Profile live sensor control",
        "diagnose_live_control.py",
        (
            SECONDS,
            MODE,
            Setting("depth", "Use stereo depth", "--depth", True, "bool"),
            Setting("device", "BLE device name", "--device", "AURORA"),
            Setting("address", "Optional known BLE address", "--address", kind="text_optional"),
            Setting("output", "New diagnostic JSON", "--out", kind="save_json"),
        ),
        ("numpy", "scipy", "pybullet", "pygame", "bleak", "depthai", "cv2", "mediapipe"),
        "Opens live sensors and the simulator. Operator calibration and a connected device are required.",
        hardware=True,
        script=True,
    ),
    "recorded_profile": Tool(
        "Profile control from a recording",
        "diagnose_live_control.py",
        (
            SECONDS,
            MODE,
            Setting("trial", "Recorded trial", "--replay", kind="recording"),
            Setting("output", "New diagnostic JSON", "--out", kind="save_json"),
        ),
        ("numpy", "scipy", "pybullet", "pygame"),
        script=True,
    ),
    "benchmark": Tool(
        "Benchmark offline processing and display",
        "benchmark_runtime.py",
        (
            Setting(
                "seconds",
                "Synthetic sensor seconds",
                "--seconds",
                5,
                "float",
                minimum=0.1,
                maximum=60,
            ),
            Setting("steps", "Physics steps", "--steps", 600, "int", minimum=1, maximum=10000),
            Setting("repeats", "Repeats", "--repeats", 3, "int", minimum=1, maximum=20),
            Setting("ui", "Measure main UI responsiveness", "--ui", False, "bool"),
            Setting("physics", "Compare physics GUI with DIRECT", "--physics-gui", False, "bool"),
            Setting(
                "keyboard", "Include keyboard display comparison", "--keyboard-gui", False, "bool"
            ),
            Setting(
                "browser",
                "Synthetic browser files",
                "--browser-files",
                0,
                "int",
                minimum=0,
                maximum=10000,
            ),
            Setting("output", "New benchmark JSON", "--output", kind="save_json"),
        ),
        ("numpy", "scipy", "pybullet", "pygame"),
        "Host processing costs only; excludes device acquisition and tracking accuracy.",
        script=True,
    ),
    "inference_benchmark": Tool(
        "Benchmark camera inference on blank images",
        "benchmark_runtime.py",
        (
            Setting("repeats", "Repeats", "--repeats", 3, "int", minimum=1, maximum=20),
            Setting("output", "New benchmark JSON", "--output", kind="save_json"),
        ),
        ("numpy", "scipy", "cv2", "mediapipe", "onnxruntime"),
        "Synthetic blank images measure model cost, not camera capture or tracking accuracy.",
        prefix=("--inference-only",),
        script=True,
    ),
}


def arguments_for(key: str, values: dict) -> list[str]:
    """Validate a desktop form and build arguments without shell parsing."""
    tool = TOOLS[key]
    physical = key in ORIN_HOST_TOOLS or (
        key in LIVE_ROBOT_TOOLS and values.get("live")
    )
    if physical and not str(values.get("host", "")).strip():
        raise ValueError("Enter the Orin SSH host from Robot before starting a physical CAN check.")
    if key == "offline_fusion" and values.get("model") and values.get("analysis") != "grip":
        raise ValueError("Select grip analysis to use a grip model.")
    if key == "motor_test" and values.get("live") and not values.get("verified"):
        raise ValueError("Select at least one verified bench axis before enabling motion.")
    if key == "mug_pickup" and physical and (not values.get("plan") or values.get("video")):
        raise ValueError("Choose a calibrated pickup plan and a live camera for the physical robot.")
    if key == "arm_twin":
        if values.get("video") and (
            physical or values.get("no_camera") or values.get("log") or values.get("tracking_source", "robot") != "robot"
        ):
            raise ValueError("For video replay choose robot and leave camera-free preview, CSV and physical control off.")
        if physical and (not values.get("axis_map") or values.get("no_camera")):
            raise ValueError("Choose an axis map and enable the camera for physical control.")
        if physical and values.get("tracking_source", "robot") != "robot":
            raise ValueError("Choose robot RGB tracking for physical control.")
        if values.get("plan") and not physical:
            raise ValueError("The taught mug plan is used only in physical mode.")
    result = list(tool.prefix)
    if key == "motor_test" and values.get("manual_zero"):
        if not values.get("live") or values.get("feedback", "estimated") != "estimated":
            raise ValueError("Manual zero requires estimated live feedback.")
        result.append("--manual-zero")
    for setting in tool.settings:
        value = values.get(setting.key, setting.default)
        if setting.kind == "bool":
            if value:
                result.append(setting.flag)
            continue
        if setting.kind in {"multi", "multi_optional"}:
            choices = [value] if isinstance(value, str) and value else list(value)
            if not choices and setting.kind == "multi_optional":
                continue
            if not choices or not set(choices) <= set(setting.choices):
                raise ValueError(f"Choose at least one {setting.label.lower()} option.")
            result.extend((setting.flag, *choices))
            continue
        if setting in V11_TABLE and (physical or str(value).strip() == str(setting.default)):
            continue
        value = str(value).strip()
        if not value and setting.kind.endswith("_optional"):
            continue
        if not value:
            raise ValueError(f"{setting.label} is required.")
        if setting.kind in {"int", "float"}:
            try:
                number = int(value) if setting.kind == "int" else float(value)
            except ValueError as error:
                raise ValueError(f"{setting.label} must be a number.") from error
            if (
                not math.isfinite(number)
                or (setting.minimum is not None and number < setting.minimum)
                or (setting.maximum is not None and number > setting.maximum)
            ):
                raise ValueError(f"{setting.label} is outside its allowed range.")
        elif setting.kind == "choice" and value not in setting.choices:
            raise ValueError(f"Choose a valid {setting.label.lower()}.")
        elif setting.kind in {
            "file",
            "file_optional",
            "recording",
            "directory",
            "new_directory",
            "output_directory",
        } or setting.kind.startswith("save_"):
            path = Path(value).expanduser()
            path = path.absolute() if setting.replace_existing else path.resolve()
            if setting.replace_existing and (path.suffix.lower() != ".zip" or path.is_dir()):
                raise ValueError(f"{setting.label}: choose a .zip file.")
            if setting.kind in {"file", "file_optional"} and not path.is_file():
                raise ValueError(f"{setting.label}: choose an existing file.")
            if setting.kind == "directory" and not path.is_dir():
                raise ValueError(f"{setting.label}: choose an existing folder.")
            if setting.kind == "recording" and not path.exists():
                raise ValueError(f"{setting.label}: choose an existing recording.")
            if (
                setting.kind == "new_directory" or setting.kind.startswith("save_")
            ) and path.exists() and not setting.replace_existing:
                raise ValueError(f"{setting.label} already exists. Choose a new output.")
            value = str(path)
        if setting.key == "mode":
            value = {"Direct pose preview": "kinematic", "Motor physics": "dynamic"}[value]
        if setting.flag and value.startswith("-"):
            result.append(f"{setting.flag}={value}")
            continue
        if setting.flag:
            result.append(setting.flag)
        result.append(value)
    if key in {"emg_train", "process_emg"} and float(values.get("overlap", 50)) >= float(
        values.get("window", 200)
    ):
        raise ValueError("Window overlap must be shorter than the window.")
    if key in {"dmp_play", "pose_play"} and values.get("loop") and values.get("headless"):
        raise ValueError("Choose either looping preview or one headless validation.")
    if (
        key == "dmp_experiment"
        and float(values.get("end", 0))
        and float(values["end"]) <= float(values.get("start", 0))
    ):
        raise ValueError("End must be after start (or 0 for the complete recording).")
    if key == "camera_check" and values.get("headless") and int(values.get("frames", 120)) == 0:
        raise ValueError("Choose a positive frame count for headless validation.")
    if key == "benchmark" and int(values.get("browser", 0)) and not values.get("ui"):
        raise ValueError("Enable UI responsiveness to benchmark the recording browser.")
    if (
        key == "serial_control"
        and values.get("output")
        and values.get("mode", MODE.default) != "Motor physics"
    ):
        raise ValueError("Detailed telemetry requires Motor physics mode.")
    return result
