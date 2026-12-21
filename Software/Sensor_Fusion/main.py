"""Command-line entry point for AURORA sensor fusion."""
import argparse
import hashlib
import importlib.util
import json
import os
import subprocess
import sys
import webbrowser
from datetime import datetime
from pathlib import Path

ENTRY_POINT = Path(__file__).resolve()
REPO_ROOT = ENTRY_POINT.parents[2]
GRIP_DIR = ENTRY_POINT.parent / "grip_fusion"
GRIP_MANIFEST = GRIP_DIR / "grip_labels.json"
GRIP_MODEL = GRIP_DIR / "Trained_LSTM.pt"
GRIP_PREVIEWS = REPO_ROOT / "outputs" / "grip_fusion_preview"
TRAJECTORY_PREVIEWS = REPO_ROOT / "outputs" / "trajectory_fusion_preview"
TRAJECTORY_EXPORTS = REPO_ROOT / "outputs" / "Trajectory_estimation"

if __name__ == "__main__" and not __package__:
    sys.path.insert(0, str(REPO_ROOT))
    __package__ = "Software.Sensor_Fusion"


def add_grip_commands(subparsers):
    from .grip_fusion import grip_fusion

    grip = subparsers.add_parser("grip", help="Classify hand phases using EMG and camera")
    commands = grip.add_subparsers(dest="grip_command", required=True)
    inspect = commands.add_parser("inspect", help="Print trial features and sequence readiness as CSV")
    train = commands.add_parser("train", help="Train from reviewed intervals in a grip manifest")
    replay = commands.add_parser("replay", help="Print predictions for a recorded trial as CSV")
    preview = commands.add_parser("preview", help="Plot raw EMG, processed features and grip phases")
    evaluate = commands.add_parser("evaluate", help="Evaluate a saved model on val or test trials")
    menu = commands.add_parser("menu", help="Open the sensor fusion terminal menu")
    for command in (inspect, train, replay, preview, evaluate, menu):
        command.add_argument("--processed-root", type=Path)
        command.add_argument("--manifest", type=Path, required=command in (train, evaluate))
    for command in (inspect, replay, preview):
        command.add_argument("subject")
        command.add_argument("trial")
    for command in (inspect, train):
        command.add_argument("--step-ms", type=int, default=100)
        command.add_argument("--steps", type=int, default=8)
        command.add_argument("--camera-age-ms", type=int, default=300)
    train.add_argument("--output", type=Path, required=True)
    train.add_argument("--epochs", type=int, default=20)
    train.add_argument("--seed", type=int, default=42)
    train.add_argument("--skip-test", action="store_true", help="Leave the test split for a separate evaluation")
    train.add_argument("--replace", action="store_true", help="Replace the checkpoint after successful training")
    evaluate.add_argument("--model", type=Path, required=True)
    evaluate.add_argument("--split", choices=("val", "test"), required=True)
    menu.set_defaults(manifest=GRIP_MANIFEST)
    menu.add_argument("--model", type=Path, default=GRIP_MODEL)
    replay.add_argument("--model", type=Path, required=True)
    preview.add_argument("--model", type=Path, help="Trained checkpoint for the prediction plot")
    preview.add_argument("--recordings-root", type=Path,
                         default=Path(__file__).resolve().parents[2] / "outputs" / "recordings")
    preview.add_argument("--output", type=Path, help="Save a PNG instead of opening a window")
    inspect.set_defaults(run_grip=grip_fusion.inspect)
    train.set_defaults(run_grip=grip_fusion.train)
    replay.set_defaults(run_grip=grip_fusion.replay)
    preview.set_defaults(run_grip=grip_fusion.preview)
    evaluate.set_defaults(run_grip=grip_fusion.evaluate)
    menu.set_defaults(run_grip=sensor_fusion_menu)


def _training_python():
    if importlib.util.find_spec("torch") is not None or os.name != "nt":
        return sys.executable, None

    runtime_file = REPO_ROOT / ".aurora" / "runtime.json"
    if runtime_file.is_file():
        prefix = Path(json.loads(runtime_file.read_text(encoding="utf-8-sig"))["prefix"])
    else:
        runtime_root = os.environ.get("AURORA_RUNTIME_ROOT")
        if not runtime_root:
            local = os.environ.get("LOCALAPPDATA")
            if not local:
                return sys.executable, None
            runtime_root = Path(local) / "aurora"
        clone_hash = hashlib.sha256(str(REPO_ROOT).encode("utf-8")).hexdigest()[:16].upper()
        prefix = Path(runtime_root) / clone_hash / "env"
    python = prefix / "python.exe"
    if not python.is_file():
        return sys.executable, None

    env = os.environ.copy()
    native_paths = (prefix, prefix / "Library" / "bin", prefix / "Scripts")
    env["PATH"] = os.pathsep.join([*map(str, native_paths), env.get("PATH", "")])
    return str(python), env


def select_number(items, label, describe=str):
    for index, item in enumerate(items, start=1):
        print(f"{index}. {describe(item)}")
    choice = input(f"{label} number (Enter to cancel): ").strip()
    if choice.isascii() and choice.isdecimal() and 1 <= int(choice) <= len(items):
        return items[int(choice) - 1]
    if choice:
        print("Invalid selection.")
    return None


def select_subject_and_trial(trials, describe=str):
    if not trials:
        print("No trials found.")
        return None
    print("\nSubjects")
    subject = select_number(sorted(trials), "Subject")
    if subject is None:
        return None
    print(f"\nTrials for {subject}")
    trial = select_number(trials[subject], "Trial", describe)
    return (subject, trial) if trial is not None else None


def run_trajectory(args, *, export=False):
    from .load_preprocessed import find_trials, resolve_processed_root

    root = resolve_processed_root(args.processed_root)
    trials = find_trials(root)
    selection = select_subject_and_trial(trials)
    if selection is None:
        return
    subject, trial = selection
    if export:
        from .trajectory_fusion.export import export_trial

        destination, summary = export_trial(subject, trial, root, TRAJECTORY_EXPORTS, trials[subject])
        print(f"Saved {len(summary['segments'])} trajectory segment(s) to {destination}")
        if summary["calibration"]["uses_selected_trial"]:
            print("Calibration was fitted on this trial; use a separate reference when evaluating accuracy.")
        return
    trial_id = trial.split("_", 1)[0]
    from .trajectory_fusion.animate_replay import render
    from .trajectory_fusion.calibration import preview_calibration
    from .trajectory_fusion.event_replay import DEFAULT_EKF_SETTINGS, estimate_trial

    fit, upper = preview_calibration(subject, trial, trials[subject], root)
    self_calibration = fit == [trial]
    if self_calibration:
        print("Preview uses calibration from the selected trial.")
    else:
        print(f"Calibration trials: forearm and lengths {', '.join(fit)}; "
              f"upper arm {', '.join(upper or fit)}.")
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    stem = TRAJECTORY_PREVIEWS / f"{subject}-{trial_id}-{timestamp}"
    csv_path = stem.with_suffix(".csv")
    gif_path = stem.with_suffix(".gif")
    counts = estimate_trial(
        subject, trial, fit, upper, csv_path, processed_root=root,
        ekf_settings=DEFAULT_EKF_SETTINGS, ekf_swing_gain=0.5,
        allow_preview_self_calibration=self_calibration,
    )
    if not counts["camera"]:
        print(f"No usable camera observations. Diagnostic CSV saved to {csv_path}")
        return
    print("Rendering the eight-second 3D preview...", flush=True)
    render(csv_path, gif_path, duration=8)
    print(f"Saved {gif_path}")
    if not webbrowser.open(gif_path.resolve().as_uri()):
        print("Open the saved GIF to play the preview.")


def sensor_fusion_menu(args):
    from .grip_fusion.grip_fusion import load_manifest

    common = ["--manifest", str(args.manifest)]
    if args.processed_root is not None:
        common.extend(("--processed-root", str(args.processed_root)))
    model = str(args.model)
    while True:
        print(
            "\n======================================"
            "\n AURORA SENSOR FUSION"
            "\n======================================"
            "\n1. Grip: Train"
            "\n2. Grip: Validate"
            "\n3. Grip: Test"
            "\n4. Grip: Save Preview"
            "\n5. Trajectory: Preview"
            "\n6. Trajectory: Export"
            "\n0. Exit"
        )
        try:
            choice = input("Select mode: ").strip()
            if choice == "0":
                return
            if choice == "1":
                epochs = input("Number of epochs (Enter to return): ").strip()
                if not epochs:
                    continue
                if not epochs.isascii() or not epochs.isdecimal() or not epochs.strip("0"):
                    print("Enter a positive whole number of epochs.")
                    continue
                command = ["train", "--output", model, "--epochs", epochs, "--skip-test", "--replace"]
            elif choice in ("2", "3"):
                if not args.model.is_file():
                    print("Train a model first.")
                    continue
                split = "val" if choice == "2" else "test"
                command = ["evaluate", "--split", split, "--model", model]
            elif choice == "4":
                trials = {}
                for entry in load_manifest(args.manifest, allow_empty_intervals=True):
                    trials.setdefault(entry.subject, []).append(entry)
                selection = select_subject_and_trial(
                    trials, lambda entry: f"{entry.trial} ({entry.split}"
                    f"{', unlabelled' if not entry.intervals else ''})",
                )
                if selection is None:
                    continue
                _, entry = selection
                timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                output = GRIP_PREVIEWS / f"{entry.subject}-{entry.trial}-{timestamp}.png"
                command = ["preview", entry.subject, entry.trial, "--output", str(output)]
                if args.model.is_file():
                    command.extend(("--model", model))
            elif choice in ("5", "6"):
                run_trajectory(args, export=choice == "6")
                continue
            else:
                print("Choose 0–6.")
                continue
            needs_model = choice != "4" or args.model.is_file()
            python, env = _training_python() if needs_model else (sys.executable, None)
            if python != sys.executable:
                print(f"Using AURORA Python: {python}", flush=True)
            subprocess.run([python, str(ENTRY_POINT), "grip", *command, *common],
                           env=env, check=False)
        except EOFError:
            return
        except KeyboardInterrupt:
            print("\nCancelled.")
            return
        except (OSError, ValueError, KeyError) as error:
            print(error)
        except ModuleNotFoundError as error:
            print(f"Required dependency {error.name} is missing. Use the AURORA Python environment.")


def main(argv=None):
    parser = argparse.ArgumentParser(description="AURORA sensor fusion")
    subparsers = parser.add_subparsers(dest="command", help="Available commands")

    add_grip_commands(subparsers)
    args = parser.parse_args(argv)
    
    if args.command == "grip":
        try:
            args.run_grip(args)
        except (OSError, ValueError, KeyError, TypeError) as error:
            parser.exit(1, f"{error}\n")
        except ModuleNotFoundError as error:
            if error.name == "matplotlib":
                parser.exit(1, "The grip preview requires Matplotlib. Use the AURORA Python environment.\n")
            if error.name != "torch":
                raise
            parser.exit(1, f"Missing training dependency {error.name}. See requirements-training.txt.\n")
    else:
        parser.print_help()


if __name__ == "__main__":
    main(sys.argv[1:] or ["grip", "menu"])
