"""Command-line entry point for AURORA sensor fusion."""
import argparse
import hashlib
import importlib.util
import json
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

ENTRY_POINT = Path(__file__).resolve()
REPO_ROOT = ENTRY_POINT.parents[2]
GRIP_MANIFEST = ENTRY_POINT.with_name("grip_labels.json")
GRIP_MODEL = ENTRY_POINT.with_name("Trained_LSTM.pt")
GRIP_PREVIEWS = REPO_ROOT / "outputs" / "grip_fusion_preview"

if __name__ == "__main__" and not __package__:
    sys.path.insert(0, str(REPO_ROOT))
    __package__ = "Software.Sensor_Fusion"


def add_grip_commands(subparsers):
    from . import grip_fusion

    grip = subparsers.add_parser("grip", help="Classify hand phases using EMG and camera")
    commands = grip.add_subparsers(dest="grip_command", required=True)
    inspect = commands.add_parser("inspect", help="Print trial features and sequence readiness as CSV")
    train = commands.add_parser("train", help="Train from reviewed intervals in a grip manifest")
    replay = commands.add_parser("replay", help="Print predictions for a recorded trial as CSV")
    preview = commands.add_parser("preview", help="Plot raw EMG, processed features and grip phases")
    evaluate = commands.add_parser("evaluate", help="Evaluate a saved model on val or test trials")
    menu = commands.add_parser("menu", help="Open the interactive GRIP terminal menu")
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
    menu.set_defaults(run_grip=grip_menu)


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


def grip_menu(args):
    from .grip_fusion import load_manifest

    common = ["--manifest", str(args.manifest)]
    if args.processed_root is not None:
        common.extend(("--processed-root", str(args.processed_root)))
    model = str(args.model)
    while True:
        print(
            "\n======================================"
            "\n AURORA SENSOR FUSION - GRIP (LSTM)"
            "\n======================================"
            "\n1. Train model"
            "\n2. Validate saved model"
            "\n3. Test saved model"
            "\n4. Save grip preview"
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
                trials = load_manifest(args.manifest, allow_empty_intervals=True)
                for index, entry in enumerate(trials, start=1):
                    status = entry.split if entry.intervals else f"{entry.split}, unlabelled"
                    print(f"{index}. {entry.subject}/{entry.trial} ({status})")
                selection = input("Select trial (Enter to return): ").strip()
                if not selection:
                    continue
                if not selection.isdecimal() or not 1 <= int(selection) <= len(trials):
                    print("Select a trial number from the list.")
                    continue
                entry = trials[int(selection) - 1]
                timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
                output = GRIP_PREVIEWS / f"{entry.subject}-{entry.trial}-{timestamp}.png"
                command = ["preview", entry.subject, entry.trial, "--output", str(output)]
                if args.model.is_file():
                    command.extend(("--model", model))
            else:
                print("Choose 0–4.")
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
