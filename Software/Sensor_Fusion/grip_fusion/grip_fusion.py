"""Causal EMG and camera features, training, and replay for hand phases."""

from __future__ import annotations

import csv
import json
import math
import subprocess
import sys
import tempfile
from collections import deque
from dataclasses import asdict, dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

from ..load_preprocessed import FusionEvent, load_trial

PHASES = ("open", "closing", "closed", "opening")
FINGERS = ("index", "middle", "ring", "pinky")
FEATURES = (
    "emg_mean", "emg_max",
    *(f"curl_{finger}" for finger in FINGERS),
    *(f"velocity_{finger}" for finger in FINGERS),
)
NS_PER_S = 1_000_000_000


@dataclass(frozen=True)
class GripConfig:
    step_ms: int = 100
    steps: int = 8
    camera_age_ms: int = 300

    def __post_init__(self):
        if any(type(value) is not int or value <= 0 for value in asdict(self).values()):
            raise ValueError("Grip step, sequence length and camera age must be positive integers.")


@dataclass(frozen=True)
class GripFrame:
    time_s: float
    values: tuple[float, ...]

    @property
    def complete(self) -> bool:
        return all(math.isfinite(value) for value in self.values)


def _number(value) -> float:
    if type(value) in (int, float) and math.isfinite(value):
        return float(value)
    return math.nan


class GripFeatures:
    """Build one frame per interval using only events at or before its endpoint."""

    def __init__(self, config: GripConfig):
        self.step_ns = config.step_ms * 1_000_000
        self.camera_age_ns = config.camera_age_ms * 1_000_000
        self.end_ns = self.step_ns
        self.last_ns = -1
        self.emg_count = 0
        self.emg_sum = 0.0
        self.emg_max = -math.inf
        self.camera = None

    def push(self, event: FusionEvent):
        time_ns = round(event.time_s * NS_PER_S)
        if time_ns < self.last_ns:
            raise ValueError("Grip features require events in timestamp order.")
        frames = self._through(time_ns - 1)
        self.last_ns = time_ns
        if event.source == "emg" and event.valid:
            activity = _number(event.state.get("activity"))
            if math.isfinite(activity):
                self.emg_count += 1
                self.emg_sum += activity
                self.emg_max = max(self.emg_max, activity)
        elif event.source == "camera":
            hand = event.state.get("hand", {})
            self.camera = None
            if event.valid and hand.get("tracking_valid") is True:
                camera_values = tuple(
                    _number(hand.get(field, {}).get(finger))
                    for field in ("finger_curl", "finger_curl_velocity")
                    for finger in FINGERS
                )
                self.camera = (time_ns, camera_values)
        return frames

    def finish(self):
        """Emit any endpoint tied with the final event in a recording."""
        return self._through(self.last_ns)

    def _through(self, time_ns):
        frames = []
        while self.end_ns <= time_ns:
            emg = (math.nan, math.nan)
            if self.emg_count:
                emg = (self.emg_sum / self.emg_count, self.emg_max)
            camera = (math.nan,) * (2 * len(FINGERS))
            if self.camera and self.end_ns - self.camera[0] <= self.camera_age_ns:
                camera = self.camera[1]
            frames.append(GripFrame(self.end_ns / NS_PER_S, emg + camera))
            self.end_ns += self.step_ns
            self.emg_count = 0
            self.emg_sum = 0.0
            self.emg_max = -math.inf
        return frames


def iter_frames(events, config):
    features = GripFeatures(config)
    for event in events:
        yield from features.push(event)
    yield from features.finish()


class GripHistory:
    """Require consecutive complete frames for the first model baseline."""

    def __init__(self, steps):
        self.frames = deque(maxlen=steps)

    def push(self, frame: GripFrame):
        if not frame.complete:
            self.frames.clear()
            return None
        self.frames.append(frame.values)
        if len(self.frames) == self.frames.maxlen:
            return np.asarray(self.frames, dtype=np.float32)
        return None


@dataclass(frozen=True)
class GripInterval:
    start_s: float
    end_s: float
    phase: str


def phase_at(intervals, time_s):
    return next(
        (interval.phase for interval in intervals if interval.start_s <= time_s < interval.end_s),
        None,
    )


@dataclass(frozen=True)
class LabelledTrial:
    subject: str
    trial: str
    split: str
    intervals: tuple[GripInterval, ...]


def load_manifest(path: Path, *, allow_empty_intervals: bool = False):
    document = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(document, dict) or document.get("time_reference") != "trial_start":
        raise ValueError("Grip manifest must use time_reference 'trial_start'.")
    if not isinstance(document.get("trials"), list) or not document["trials"]:
        raise ValueError("Grip manifest needs a non-empty trials list.")
    trials = []
    for entry in document["trials"]:
        if not isinstance(entry, dict) or not isinstance(entry.get("intervals"), list):
            raise ValueError("Each grip trial needs a subject, trial, split and intervals list.")
        if not all(isinstance(entry.get(key), str) and entry[key] for key in ("subject", "trial")):
            raise ValueError("Each grip trial needs a subject and trial ID.")
        split = entry.get("split")
        if split not in ("train", "val", "test"):
            raise ValueError("Each grip trial needs a split of train, val or test.")
        intervals = []
        previous_end = 0.0
        for item in entry["intervals"]:
            if not isinstance(item, dict):
                raise ValueError(f"{entry['trial']}: expected a grip interval object.")
            start = _number(item["start_s"])
            end = _number(item["end_s"])
            phase = item["phase"]
            if not (math.isfinite(start) and math.isfinite(end)
                    and previous_end <= start < end and phase in PHASES):
                raise ValueError(f"{entry['trial']}: invalid or overlapping grip interval {item}.")
            intervals.append(GripInterval(start, end, phase))
            previous_end = end
        if not intervals and not allow_empty_intervals:
            raise ValueError(f"{entry['trial']}: no reviewed grip intervals.")
        trials.append(LabelledTrial(entry["subject"], entry["trial"], split, tuple(intervals)))
    return trials


def _manifest_intervals(args, recording):
    if args.manifest is None:
        return ()
    trial_folder = recording.events_path.parent.name
    for entry in load_manifest(args.manifest, allow_empty_intervals=True):
        if entry.subject != args.subject:
            continue
        if entry.trial != trial_folder and not trial_folder.startswith(entry.trial + "_"):
            continue
        candidate = load_trial(entry.subject, entry.trial, processed_root=args.processed_root)
        if candidate.events_path == recording.events_path:
            return entry.intervals
    raise ValueError("The selected trial is missing from the grip manifest.")


def _trial_sequences(recording, intervals, config):
    history = GripHistory(config.steps)
    sequences, labels = [], []
    for frame in iter_frames(recording.iter_events(), config):
        sequence = history.push(frame)
        phase = phase_at(intervals, frame.time_s)
        if sequence is not None and phase is not None:
            sequences.append(sequence)
            labels.append(PHASES.index(phase))
    return sequences, labels


def inspect(args):
    config = GripConfig(args.step_ms, args.steps, args.camera_age_ms)
    recording = load_trial(args.subject, args.trial, processed_root=args.processed_root)
    intervals = _manifest_intervals(args, recording)
    history = GripHistory(config.steps)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("time_s", *FEATURES, "sequence_ready", "label"))
    for frame in iter_frames(recording.iter_events(), config):
        ready = history.push(frame) is not None
        writer.writerow((frame.time_s, *frame.values, int(ready), phase_at(intervals, frame.time_s)))


@lru_cache(maxsize=1)
def _lstm_class():
    """Load PyTorch only when constructing a model."""
    import torch.nn as nn

    class SimpleLSTM(nn.Module):
        def __init__(self, input_dim, hidden_dim, num_classes, dropout=0.5):
            super().__init__()
            self.lstm = nn.LSTM(input_size=input_dim, hidden_size=hidden_dim, batch_first=True)
            self.dropout = nn.Dropout(dropout)
            self.fc = nn.Linear(hidden_dim, num_classes)

        def forward(self, x):
            _, (h_n, _) = self.lstm(x)
            h = self.dropout(h_n[-1])
            return self.fc(h)

    return SimpleLSTM


def get_simple_lstm(input_dim, hidden_dim=32, num_classes=2, dropout=0.5):
    return _lstm_class()(input_dim=input_dim, hidden_dim=hidden_dim, num_classes=num_classes, dropout=dropout)


def train_epoch(model, loader, criterion, optimizer, device):
    """
    Train the model for one epoch.

    Args:
        model: The model to train.
        loader: The data loader.
        criterion: The loss function.
        optimizer: The optimizer.
        device: The device to train on.

    Returns:
        Tuple of (mean loss, accuracy)
    """
    model.train()
    total_loss, correct = 0, 0
    for xb, yb in loader:
        xb, yb = xb.to(device), yb.to(device)
        optimizer.zero_grad()
        logits = model(xb)
        loss = criterion(logits, yb)
        loss.backward()
        optimizer.step()
        total_loss += loss.item() * len(xb)
        correct += (logits.argmax(1) == yb).sum().item()
    return total_loss / len(loader.dataset), correct / len(loader.dataset)


def eval_model(model, loader, criterion, device):
    """
    Evaluate the model for one epoch.

    Args:
        model: The model to evaluate.
        loader: The data loader.
        criterion: The loss function.
        device: The device to evaluate on.

    Returns:
        Tuple of (mean loss, accuracy)
    """
    import torch

    model.eval()
    total_loss, correct = 0, 0
    with torch.no_grad():
        for xb, yb in loader:
            xb, yb = xb.to(device), yb.to(device)
            logits = model(xb)
            total_loss += criterion(logits, yb).item() * len(xb)
            correct += (logits.argmax(1) == yb).sum().item()
    return total_loss / len(loader.dataset), correct / len(loader.dataset)


def _report(model, loader, device, split):
    import torch

    matrix = np.zeros((len(PHASES), len(PHASES)), dtype=np.int64)
    model.eval()
    with torch.inference_mode():
        for x, y in loader:
            predicted = model(x.to(device)).argmax(dim=1).cpu().numpy()
            np.add.at(matrix, (y.numpy(), predicted), 1)
    support = matrix.sum(axis=1)
    for index, phase in enumerate(PHASES):
        recall = f"{matrix[index, index] / support[index]:.3f}" if support[index] else "n/a"
        print(f"{split} {phase}: support={support[index]} recall={recall} row={matrix[index].tolist()}")


def _labelled_splits(args, config, selected):
    splits = {name: ([], []) for name in selected}
    seen = set()
    for entry in load_manifest(args.manifest, allow_empty_intervals=True):
        if not entry.intervals:
            print(f"Skipping unlabelled trial {entry.subject}/{entry.trial}.")
            continue
        recording = load_trial(entry.subject, entry.trial, processed_root=args.processed_root)
        path = recording.events_path.resolve()
        if path in seen:
            raise ValueError(f"Trial appears more than once in the grip manifest: {path.parent.name}")
        seen.add(path)
        if entry.split not in splits:
            continue
        sequences, labels = _trial_sequences(recording, entry.intervals, config)
        if not labels:
            raise ValueError(f"{entry.subject}/{entry.trial} has no labelled complete grip sequences.")
        splits[entry.split][0].extend(sequences)
        splits[entry.split][1].extend(labels)
        print(f"{entry.split} {entry.subject}/{entry.trial}: {len(labels)} sequences")
    return splits


def train(args):
    import torch
    from torch import nn
    from torch.utils.data import DataLoader, TensorDataset


    config = GripConfig(args.step_ms, args.steps, args.camera_age_ms)
    if args.epochs < 1:
        raise ValueError("Epochs must be positive.")
    if args.output.exists() and not args.replace:
        raise ValueError(f"Checkpoint already exists: {args.output}")
    selected = ("train", "val") if args.skip_test else ("train", "val", "test")
    splits = _labelled_splits(args, config, selected)

    if set(splits["train"][1]) != set(range(len(PHASES))):
        raise ValueError("Training sequences must cover all four grip phases. Check inspect and the manifest.")
    train_frames = np.asarray(splits["train"][0], dtype=np.float32).reshape(-1, len(FEATURES))
    mean = train_frames.mean(axis=0, dtype=np.float64).astype(np.float32)
    scale = train_frames.std(axis=0, dtype=np.float64).astype(np.float32)
    scale[scale == 0] = 1
    torch.manual_seed(args.seed)
    loaders = {
        split: DataLoader(
            TensorDataset(torch.from_numpy((np.asarray(x) - mean) / scale), torch.tensor(y, dtype=torch.long)),
            batch_size=64, shuffle=split == "train",
        )
        for split, (x, y) in splits.items() if y
    }

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = get_simple_lstm(len(FEATURES), hidden_dim=32, num_classes=len(PHASES)).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=1e-3)
    criterion = nn.CrossEntropyLoss()
    for epoch in range(1, args.epochs + 1):
        loss, accuracy = train_epoch(model, loaders["train"], criterion, optimizer, device)
        report = f"Epoch {epoch}: train loss={loss:.4f} accuracy={accuracy:.3f}"
        if "val" in loaders:
            loss, accuracy = eval_model(model, loaders["val"], criterion, device)
            report += f" | val loss={loss:.4f} accuracy={accuracy:.3f}"
        print(report)
    for split in ("val", "test"):
        if split in loaders:
            _report(model, loaders[split], device, split)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    checkpoint = {
        "version": 1,
        "config": asdict(config),
        "features": FEATURES,
        "phases": PHASES,
        "mean": mean.tolist(),
        "scale": scale.tolist(),
        "weights": model.state_dict(),
    }
    if args.replace:
        with tempfile.TemporaryDirectory(dir=args.output.parent) as directory:
            pending = Path(directory) / args.output.name
            torch.save(checkpoint, pending)
            pending.replace(args.output)
    else:
        with args.output.open("xb") as stream:
            torch.save(checkpoint, stream)
    print(f"Saved {args.output}")


class GripPredictor:
    """Share the trained model and rolling history between replay and future live use."""

    def __init__(self, checkpoint: Path):
        import torch

        saved = torch.load(checkpoint, map_location="cpu", weights_only=True)
        if saved["version"] != 1 or saved["features"] != FEATURES or saved["phases"] != PHASES:
            raise ValueError("Incompatible grip checkpoint.")
        self.config = GripConfig(**saved["config"])
        self.mean = np.asarray(saved["mean"], dtype=np.float32)
        self.scale = np.asarray(saved["scale"], dtype=np.float32)
        self.model = get_simple_lstm(len(FEATURES), hidden_dim=32, num_classes=len(PHASES))
        self.model.load_state_dict(saved["weights"])
        self.model.eval()
        self.reset()

    def reset(self):
        self.history = GripHistory(self.config.steps)

    def predict(self, frame: GripFrame):
        import torch

        sequence = self.history.push(frame)
        if sequence is None:
            return None, None
        tensor = torch.from_numpy((sequence - self.mean) / self.scale).unsqueeze(0)
        with torch.inference_mode():
            probabilities = self.model(tensor).softmax(dim=1)[0]
            confidence, index = probabilities.max(dim=0)
        return PHASES[index.item()], confidence.item()


def evaluate(args):
    import torch
    from torch.utils.data import DataLoader, TensorDataset


    predictor = GripPredictor(args.model)
    sequences, labels = _labelled_splits(args, predictor.config, (args.split,))[args.split]
    if not labels:
        raise ValueError(f"No {args.split} trials with labelled sequences in the manifest.")
    values = (np.asarray(sequences) - predictor.mean) / predictor.scale
    dataset = TensorDataset(torch.from_numpy(values), torch.tensor(labels, dtype=torch.long))
    loader = DataLoader(dataset, batch_size=64)
    device = torch.device("cpu")
    loss, accuracy = eval_model(predictor.model, loader, torch.nn.CrossEntropyLoss(), device)
    print(f"{args.split} loss={loss:.4f} accuracy={accuracy:.3f}")
    _report(predictor.model, loader, device, args.split)


def _predictions(events, predictor, intervals):
    for frame in iter_frames(events, predictor.config):
        phase, confidence = predictor.predict(frame)
        yield frame.time_s, phase, confidence, phase_at(intervals, frame.time_s)


def replay(args):
    recording = load_trial(args.subject, args.trial, processed_root=args.processed_root)
    intervals = _manifest_intervals(args, recording)
    predictor = GripPredictor(args.model)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("time_s", "prediction", "probability", "label"))
    writer.writerows(_predictions(recording.iter_events(), predictor, intervals))


def _raw_emg(path, origin_ns, end_s, aligned_stamps):
    times, values = [], []
    with path.open(newline="", encoding="utf-8-sig") as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["synced_host_monotonic_ns"])
            if aligned_stamps:
                if stamp not in aligned_stamps:
                    continue
                stamp = aligned_stamps[stamp]
            time_s = (stamp - origin_ns) / NS_PER_S
            if 0 <= time_s <= end_s:
                times.append(time_s)
                values.append(float(row["value"]))
    return times, values


def _preview_predictions(args):
    # Keep PyTorch and Matplotlib in separate processes on Windows, where
    # their native libraries can load conflicting OpenMP runtimes.
    command = [
        sys.executable, str(Path(__file__).resolve().parents[1] / "main.py"), "grip", "replay",
        args.subject, args.trial, "--model", str(args.model),
    ]
    if args.processed_root is not None:
        command.extend(("--processed-root", str(args.processed_root)))
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        detail = result.stderr.strip() or f"exit status {result.returncode}"
        raise ValueError(f"GRIP replay failed: {detail}")
    return list(csv.DictReader(result.stdout.splitlines()))


def preview(args):
    import matplotlib

    if args.output:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    recording = load_trial(args.subject, args.trial, processed_root=args.processed_root)
    intervals = _manifest_intervals(args, recording)
    events = list(recording.iter_events())
    if not events:
        raise ValueError(f"No exported sensor events in {recording.events_path}.")
    summary = recording.summary or {}
    origin_ns = summary.get("trial_start_ns")
    if origin_ns is None:
        origin_ns = events[0].timestamp_ns - round(events[0].time_s * NS_PER_S)
    export_window = summary.get("fusion_input", {}).get("window_s")
    end_s = export_window[1] if export_window else events[-1].time_s
    raw_path = args.recordings_root / args.subject / recording.events_path.parent.name / "ble" / "emg.csv"
    emg = [event for event in events if event.source == "emg"]
    aligned_stamps = {event.state["input_timestamp_ns"]: event.timestamp_ns
                      for event in emg if event.state.get("input_timestamp_ns") is not None}
    raw_times, raw_values = _raw_emg(raw_path, origin_ns, end_s, aligned_stamps)
    camera = [event for event in events if event.source == "camera"]

    figure, (emg_axis, curl_axis, velocity_axis, phase_axis) = plt.subplots(
        4, 1, sharex=True, figsize=(13, 9), layout="constrained",
    )
    try:
        figure.suptitle(f"{args.subject}/{recording.events_path.parent.name} | GRIP")
        emg_axis.plot(raw_times, raw_values, color="0.35", linewidth=0.6, label="Raw EMG")
        emg_axis.set_ylabel("Raw EMG (ADC counts)")
        emg_axis.legend(loc="upper left")
        activity_axis = emg_axis.twinx()
        activity_axis.plot(
            [event.time_s for event in emg],
            [_number(event.state.get("activity")) if event.valid else math.nan for event in emg],
            color="tab:purple", linewidth=1, label="Processed EMG activity",
        )
        activity_axis.set_ylabel("EMG activity")
        activity_axis.legend(loc="upper right")

        for axis, field, units in (
            (curl_axis, "finger_curl", "Finger curl (°)"),
            (velocity_axis, "finger_curl_velocity", "Curl velocity (°/s)"),
        ):
            times = [event.time_s for event in camera]
            hands = [event.state["hand"] if event.valid else {} for event in camera]
            for finger in FINGERS:
                axis.plot(
                    times,
                    [_number(hand.get(field, {}).get(finger)) if hand.get("tracking_valid")
                     else math.nan for hand in hands],
                    linestyle="none", marker=".", label=finger,
                )
            axis.set_ylabel(units)
            axis.legend(loc="upper right", ncol=len(FINGERS))
        velocity_axis.axhline(0, color="0.6", linewidth=0.8)

        for index, interval in enumerate(intervals):
            phase_axis.hlines(
                PHASES.index(interval.phase), interval.start_s, interval.end_s,
                color="0.35", linestyle="--", linewidth=2,
                label=getattr(args, "reference_label", "Reviewed label") if index == 0 else None,
            )
        if args.model:
            predictions = _preview_predictions(args)
            phase_axis.plot(
                [float(row["time_s"]) for row in predictions],
                [PHASES.index(row["prediction"]) if row["prediction"] else math.nan
                 for row in predictions],
                drawstyle="steps-post", marker=".", markersize=3,
                color="tab:blue", label="LSTM prediction",
            )
            if not any(row["prediction"] for row in predictions):
                phase_axis.text(0.02, 0.9, "No complete prediction sequence", transform=phase_axis.transAxes)
        else:
            note = getattr(args, "phase_note", "Provide --model to plot LSTM predictions")
            if note:
                phase_axis.text(0.02, 0.9, note, transform=phase_axis.transAxes)
        if intervals or args.model:
            phase_axis.legend(loc="upper right")
        phase_axis.set_yticks(range(len(PHASES)), [f"{i} {phase}" for i, phase in enumerate(PHASES)])
        phase_axis.set(ylim=(-0.4, 3.6), xlabel="Time from trial start (s)")
        if end_s > 0:
            phase_axis.set_xlim(0, end_s)
        for axis in (emg_axis, curl_axis, velocity_axis, phase_axis):
            axis.grid(alpha=0.2)

        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open("xb") as stream:
                figure.savefig(stream, format="png", dpi=150)
            print(f"Saved {args.output}")
        else:
            from matplotlib.widgets import MultiCursor

            axes = (emg_axis, activity_axis, curl_axis, velocity_axis, phase_axis)
            for axis in axes:
                axis.format_coord = lambda time_s, value: f"t = {time_s:.3f} s   y = {value:.2f}"
            cursor = MultiCursor(figure.canvas, axes, color="0.35", lw=0.8)
            plt.show()
            cursor.disconnect()
    finally:
        plt.close(figure)
