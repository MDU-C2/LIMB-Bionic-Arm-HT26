# Majd, Christian
"""Shared paths, settings and tool checks for the app."""

from __future__ import annotations

import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

from aurora.paths import (
    CHECKOUT_DIRECTORY,
    MODEL_DIRECTORY,
    PACKAGE_DIRECTORY,
    REPOSITORY_ROOT,
    RESOURCE_DIRECTORY,
)

GUI_DIR = Path(__file__).resolve().parent


def python_runtime_environment(python: Path, environment: dict[str, str]) -> dict[str, str]:
    """Supply native DLL search paths even when Python was launched without Conda."""
    result = environment.copy()
    prefix = python.parent
    if os.name == "nt" and (prefix / "Library" / "bin").is_dir():
        paths = [prefix, prefix / "Library" / "bin", prefix / "Scripts"]
        result["PATH"] = os.pathsep.join(map(str, paths)) + os.pathsep + result.get("PATH", "")
    result["PYTHONFAULTHANDLER"] = "1"
    return result


os.environ.update(python_runtime_environment(Path(sys.executable), dict(os.environ)))

INTERACTIVE_SIMULATION_SCRIPT = PACKAGE_DIRECTORY / "simulation" / "interactive" / "__main__.py"
POSE_RECORDING_SCRIPT = PACKAGE_DIRECTORY / "simulation" / "pose_playback.py"
MOVEMENT_RECOGNITION_SCRIPT = PACKAGE_DIRECTORY / "ml" / "recognition.py"
MOVEMENT_MODEL = MODEL_DIRECTORY / "movement_gru.onnx"
DEFAULT_RECORDINGS_DIRECTORY = Path("outputs/recordings")
DEFAULT_REFERENCE_DIRECTORY = Path("outputs/recordings/movement")
DOCUMENTATION_FILE = RESOURCE_DIRECTORY / "docs" / "workflow-guide.md"
FIRMWARE_WORKSPACE_SCRIPT = GUI_DIR / "firmware_workspace.py"

RECORDING_EXTENSIONS = {
    ".jsonl",
    ".png",
    ".zip",
    ".avi",
    ".bag",
    ".csv",
    ".flac",
    ".json",
    ".mcap",
    ".mkv",
    ".mov",
    ".mp3",
    ".mp4",
    ".npy",
    ".npz",
    ".wav",
    ".webm",
}
RECORDING_ENTRYPOINT_PREFIXES = ("record", "capture")
RECORDER_DETAILS = {
    "record_high_rate_serial.py": (
        "USB diagnostics with raw lines and per-sample timestamped CSV."
    ),
    "record_ble_sensors.py": ("Synchronized AURORA BLE recorder for dual-IMU and EMG data."),
    "record_serial_sensors.py": (
        "Serial recorder for newline-delimited JSON and other sensor messages."
    ),
    "record_oak_pose.py": (
        "OAK-D video, selected-arm pose, and hand landmarks. Stereo depth is optional."
    ),
}

# Keep the colours the same across tabs.
BACKGROUND = "#f3f5f9"
CARD = "#ffffff"
INK = "#172033"
MUTED = "#667085"
ACCENT = "#3157d5"
ACCENT_ACTIVE = "#2546b8"
SUCCESS = "#18794e"
WARNING = "#a15c00"
ERROR = "#b42318"
CONSOLE = "#111827"


@dataclass(frozen=True)
class FirmwareProject:
    """A firmware directory and the command-line tool that operates it."""

    directory: Path
    system: str
    executable: str


@dataclass(frozen=True)
class TabDefinition:
    """Describe one notebook tab without coupling tab order to UI setup."""

    key: str
    title: str
    builder_name: str


TAB_DEFINITIONS = (
    TabDefinition("info", "Instructions", "_build_info_tab"),
    TabDefinition("simulation", "Simulation", "_build_simulation_tab"),
    TabDefinition("robot", "Robot", "_build_robot_control_tab"),
    TabDefinition("connections", "Sensors", "_build_connections_tab"),
    TabDefinition("recording", "Record", "_build_recording_tab"),
    TabDefinition("recordings", "Review", "_build_recordings_tab"),
    TabDefinition("advanced", "Tools", "_build_advanced_tools_tab"),
)


def project_path(value: str | Path) -> Path:
    """Resolve a path entered in the GUI relative to the repository."""
    path = Path(value).expanduser()
    return path if path.is_absolute() else REPOSITORY_ROOT / path


def display_path(path: Path) -> str:
    """Prefer a portable repository-relative path for display."""
    try:
        return str(path.resolve().relative_to(REPOSITORY_ROOT.resolve()))
    except ValueError:
        return str(path)


def open_path(path: Path) -> None:
    """Open a local file or directory with the operating system."""
    if sys.platform == "win32":
        os.startfile(path)  # type: ignore[attr-defined]
    elif sys.platform == "darwin":
        subprocess.Popen(["open", str(path)])
    else:
        subprocess.Popen(["xdg-open", str(path)])


def serial_ports() -> list[str]:
    """Return connected serial ports, preferring pyserial's live enumeration."""
    try:
        from serial.tools import list_ports

        ports = sorted({str(port.device) for port in list_ports.comports()})
        if ports:
            return ports
    except (ImportError, OSError):
        pass

    # Keep the launcher useful before pyserial is installed. On Windows the
    # registry still exposes native-USB ESP32 ports such as the C3's CDC port.
    if sys.platform == "win32":
        try:
            import winreg

            key = winreg.OpenKey(
                winreg.HKEY_LOCAL_MACHINE,
                r"HARDWARE\DEVICEMAP\SERIALCOMM",
            )
            ports: list[str] = []
            index = 0
            while True:
                try:
                    _, value, _ = winreg.EnumValue(key, index)
                except OSError:
                    break
                ports.append(str(value))
                index += 1
            winreg.CloseKey(key)
            return sorted(set(ports))
        except OSError:
            return []

    device_root = Path("/dev")
    patterns = ("ttyACM*", "ttyUSB*", "cu.*")
    return sorted(str(path) for pattern in patterns for path in device_root.glob(pattern))


def console_python(path: Path) -> Path:
    """Prefer python.exe over pythonw.exe so child output can be captured."""
    if path.name.lower() == "pythonw.exe":
        candidate = path.with_name("python.exe")
        if candidate.is_file():
            return candidate
    return path


def simulation_python_candidates() -> list[Path]:
    """Return likely interpreters without relying on the clone location."""
    candidates: list[Path] = []
    configured = os.environ.get("AURORA_SIMULATION_PYTHON")
    if configured:
        candidates.append(Path(configured).expanduser())

    relative_python = Path("python.exe") if os.name == "nt" else Path("bin/python")
    try:
        runtime = json.loads(
            (REPOSITORY_ROOT / ".aurora/runtime.json").read_text(encoding="utf-8-sig")
        )
        candidates.append(Path(runtime["prefix"]) / relative_python)
    except (OSError, ValueError, KeyError, TypeError):
        pass
    candidates.append(REPOSITORY_ROOT / ".aurora" / "env" / relative_python)
    candidates.append(console_python(Path(sys.executable)))
    if os.name == "nt":
        candidates.extend(
            [
                REPOSITORY_ROOT / ".venv" / "Scripts" / "python.exe",
                REPOSITORY_ROOT / "venv" / "Scripts" / "python.exe",
            ]
        )
    else:
        candidates.extend(
            [
                REPOSITORY_ROOT / ".venv" / "bin" / "python",
                REPOSITORY_ROOT / "venv" / "bin" / "python",
            ]
        )

    conda_prefix = os.environ.get("CONDA_PREFIX")
    if conda_prefix:
        candidates.append(Path(conda_prefix) / relative_python)

    environment_roots: list[Path] = []
    mamba_root = os.environ.get("MAMBA_ROOT_PREFIX")
    if mamba_root:
        environment_roots.append(Path(mamba_root))
    local_data = os.environ.get("LOCALAPPDATA")
    if local_data:
        environment_roots.append(Path(local_data) / "micromamba")
    environment_roots.extend(
        [
            Path.home() / ".local" / "share" / "mamba",
            Path.home() / "micromamba",
            Path.home() / "miniconda3",
            Path.home() / "anaconda3",
            Path.home() / ".conda",
        ]
    )
    for root in environment_roots:
        for name in ("aurora", "aurora-simulation"):
            candidates.append(root / "envs" / name / relative_python)

    unique: list[Path] = []
    seen: set[str] = set()
    for candidate in candidates:
        normalized = console_python(candidate).resolve()
        key = os.path.normcase(str(normalized))
        if key not in seen:
            seen.add(key)
            unique.append(normalized)
    return unique


@lru_cache(maxsize=128)
def has_python_dependencies(python: Path, modules: tuple[str, ...]) -> bool:
    """Return whether an interpreter imports the requested modules."""
    if not python.is_file():
        return False
    creation_flags = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
    imports = "; ".join(f"import {module}" for module in modules)
    try:
        result = subprocess.run(
            [str(python), "-c", imports],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            timeout=12,
            check=False,
            creationflags=creation_flags,
            env=python_runtime_environment(python, dict(os.environ)),
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0


def find_simulation_python() -> Path | None:
    """Find the physics and keyboard-display packages independently of sensors."""
    for candidate in simulation_python_candidates():
        if has_python_dependencies(
            candidate,
            ("numpy", "scipy", "pybullet", "pygame"),
        ):
            return candidate
    return None


def environment_name(python: Path | None) -> str:
    """Return a concise display name for a Python environment."""
    if python is None:
        return "Not found"
    parent = python.parent
    if parent.name.lower() in {"bin", "scripts"}:
        parent = parent.parent
    return parent.name or python.name


def discover_recording_programs() -> dict[str, Path]:
    """Find the installed recording commands."""
    discovered: dict[str, Path] = {}
    source_root = PACKAGE_DIRECTORY / "recording"
    if not source_root.is_dir():
        return discovered
    for path in source_root.rglob("*.py"):
        if path.name == "record_cup_trials.py":
            continue  # The cup controls manage this worker's trial commands.
        if not path.name.lower().startswith(RECORDING_ENTRYPOINT_PREFIXES):
            continue
        try:
            content = path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        if "__main__" in content:
            discovered[display_path(path)] = path
    return dict(sorted(discovered.items()))


def discover_firmware_projects() -> dict[str, FirmwareProject]:
    """Find native ESP-IDF projects below ``firmware``."""
    projects: dict[str, FirmwareProject] = {}
    root = RESOURCE_DIRECTORY / "firmware"
    if not root.is_dir():
        return projects
    for path in root.rglob("CMakeLists.txt"):
        directory = path.parent
        if directory.is_relative_to(root / "robot/components"):
            continue
        try:
            content = path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        if "project(" in content and "IDF_PATH" in content:
            projects[display_path(directory)] = FirmwareProject(
                directory,
                "ESP-IDF",
                "idf.py",
            )
    return dict(sorted(projects.items()))


@lru_cache(maxsize=32)
def resolve_firmware_tool(project: FirmwareProject) -> tuple[str, ...] | None:
    """Resolve native IDF first, then a project-pinned ESP-IDF PlatformIO."""
    executable = shutil.which(project.executable)
    if executable:
        return (executable,)

    configuration = project.directory / "platformio.ini"
    try:
        content = configuration.read_text(encoding="utf-8", errors="ignore")
    except OSError:
        return None
    if re.search(r"(?im)^\s*framework\s*=\s*espidf\s*$", content) is None:
        return None

    platformio = shutil.which("platformio")
    if platformio is None and os.name == "nt":
        local = Path.home() / ".platformio" / "penv" / "Scripts" / "platformio.exe"
        if local.is_file():
            platformio = str(local)
    if platformio:
        return (platformio,)
    if importlib.util.find_spec("platformio") is not None:
        # The simulation environment installs PlatformIO as a Python module.
        # It does not always create a PATH-visible platformio.exe on Windows.
        return (str(console_python(Path(sys.executable))), "-m", "platformio")
    return None


def firmware_command(
    project: FirmwareProject,
    action: str,
    port: str = "",
) -> list[str] | None:
    """Build the supported command line for a firmware action."""
    tool = resolve_firmware_tool(project)
    if tool is None:
        return None
    if action not in {"build", "flash", "monitor"}:
        raise ValueError(f"Unsupported firmware action: {action}")

    is_platformio = tool[-1] == "platformio" or Path(tool[0]).stem.lower() == "platformio"
    if is_platformio:
        command = [*tool, "run"]
        if action == "build":
            pass
        elif action == "flash":
            command.extend(["-t", "upload", "--upload-port", port])
        else:
            command = [*tool, "device", "monitor", "--port", port]
    else:
        command = list(tool)
        if action in {"flash", "monitor"}:
            command.extend(["-p", port])
        command.append(action)

    # Build from a source mirror when the toolchain cannot use the checkout path.
    if CHECKOUT_DIRECTORY is None or any(
        character.isspace() for character in str(project.directory.resolve())
    ):
        return [
            str(console_python(Path(sys.executable))),
            str(FIRMWARE_WORKSPACE_SCRIPT),
            "--project",
            str(project.directory),
            "--",
            *command,
        ]
    return command
