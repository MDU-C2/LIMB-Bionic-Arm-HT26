"""Read AURORA's time-ordered preprocessing export.

Run with a subject ID and trial ID to inspect a recording. Configure
AURORA_PROCESSED_ROOT once if this file lives outside the AURORA repository.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

EXPORT_FILENAME = "fusion_events.jsonl"
PROCESSED_ROOT_ENV = "AURORA_PROCESSED_ROOT"


@dataclass(frozen=True)
class FusionEvent:
    source: str
    time_s: float
    timestamp_ns: int
    valid: bool
    state: dict


@dataclass(frozen=True)
class PreprocessedTrial:
    events_path: Path
    summary: dict | None

    def iter_events(self) -> Iterator[FusionEvent]:
        """Yield sensor events in saved order using their existing trial-relative time."""
        previous_time = -math.inf
        with self.events_path.open(encoding="utf-8-sig") as file:
            for line_number, line in enumerate(file, start=1):
                if not line.strip():
                    continue
                try:
                    event = decode_event(json.loads(line))
                    if event.time_s < previous_time:
                        raise ValueError("time_s moved backwards")
                except ValueError as exc:
                    raise ValueError(f"{self.events_path}:{line_number}: {exc}") from exc
                previous_time = event.time_s
                yield event


def decode_event(record) -> FusionEvent:
    if not isinstance(record, dict):
        raise ValueError("expected a JSON object")
    source = record.get("source")
    time_s = record.get("time_s")
    timestamp_ns = record.get("timestamp_ns")
    valid = record.get("valid")
    state = record.get("state")
    if not isinstance(source, str) or not source:
        raise ValueError("source must be a non-empty string")
    if type(time_s) not in (int, float) or not math.isfinite(time_s) or time_s < 0:
        raise ValueError("time_s must be finite and non-negative")
    if type(timestamp_ns) is not int or type(valid) is not bool or not isinstance(state, dict):
        raise ValueError("expected an integer timestamp_ns, boolean valid, and object state")
    if state.get("timestamp_ns") != timestamp_ns:
        raise ValueError("state timestamp does not match the event")
    return FusionEvent(source, float(time_s), timestamp_ns, valid, state)


def resolve_processed_root(processed_root: str | Path | None = None) -> Path:
    """Resolve the data root independently of the working directory by default."""
    if processed_root is not None:
        return Path(processed_root).expanduser().resolve()
    configured = os.environ.get(PROCESSED_ROOT_ENV)
    if configured:
        path = Path(configured).expanduser()
        if not path.is_absolute():
            raise ValueError(f"{PROCESSED_ROOT_ENV} must be an absolute path")
        return path.resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / "Software" / "Preprocessing" / "main.py").is_file():
            return parent / "outputs" / "processed"
    raise FileNotFoundError(
        f"AURORA project root unavailable. Set {PROCESSED_ROOT_ENV} or pass --processed-root."
    )


def find_trials(processed_root: Path) -> dict[str, list[str]]:
    if not processed_root.is_dir():
        raise FileNotFoundError(f"Processed recordings directory not found: {processed_root}")
    trials = {}
    for path in sorted(processed_root.glob(f"*/T*/{EXPORT_FILENAME}")):
        trials.setdefault(path.parent.parent.name, []).append(path.parent.name)
    return trials


def load_trial(
    subject: str, trial: str, *, processed_root: str | Path | None = None,
) -> PreprocessedTrial:
    """Open a subject's trial by full directory name or unique T-number."""
    for name in (subject, trial):
        if not name or name in (".", "..") or Path(name).name != name or "/" in name or "\\" in name:
            raise ValueError("subject and trial must be individual directory names")
    subject_root = resolve_processed_root(processed_root) / subject
    if not subject_root.is_dir():
        raise FileNotFoundError(f"No processed recordings for {subject} under {subject_root.parent}")

    directory = subject_root / trial
    if not directory.is_dir():
        matches = sorted(path for path in subject_root.iterdir()
                         if path.is_dir() and path.name.startswith(trial + "_"))
        if not matches:
            raise FileNotFoundError(f"No trial {trial} under {subject_root}")
        if len(matches) > 1:
            names = ", ".join(path.name for path in matches)
            raise ValueError(f"Trial {trial} is ambiguous. Use a full directory name: {names}")
        directory = matches[0]

    events_path = directory / EXPORT_FILENAME
    if not events_path.is_file():
        raise FileNotFoundError(f"{events_path} is missing. Export the trial in Preprocessing first.")
    summary_path = directory / "summary.json"
    summary = None
    if summary_path.is_file():
        summary = json.loads(summary_path.read_text(encoding="utf-8-sig"))
        if not isinstance(summary, dict):
            raise ValueError(f"{summary_path}: expected a JSON object")
    return PreprocessedTrial(events_path, summary)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("subject", help="Subject directory, for example S100")
    parser.add_argument("trial", help="Trial ID, for example T024, or the full directory name")
    parser.add_argument("--processed-root", type=Path, help="Override the processed recordings directory")
    args = parser.parse_args()
    try:
        recording = load_trial(args.subject, args.trial, processed_root=args.processed_root)
        coverage = {}
        for event in recording.iter_events():
            count, first, _ = coverage.get(event.source, (0, event.time_s, event.time_s))
            coverage[event.source] = (count + 1, first, event.time_s)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    print(recording.events_path)
    for source, (count, first, last) in sorted(coverage.items()):
        print(f"{source}: {count} events, {first:.3f}–{last:.3f} s")
    if not coverage:
        print("No sensor events in the exported interval.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
