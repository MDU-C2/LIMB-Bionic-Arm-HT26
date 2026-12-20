# Jonas Gerne, Majd
"""Causal EMG and camera features and optional checkpoint replay for hand phases."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import asdict, dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

from ..load_preprocessed import FusionEvent

PHASES = ("open", "closing", "closed", "opening")
FINGERS = ("index", "middle", "ring", "pinky")
FEATURES = (
    "emg_mean",
    "emg_max",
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
    return _lstm_class()(
        input_dim=input_dim, hidden_dim=hidden_dim, num_classes=num_classes, dropout=dropout
    )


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
        if (
            self.mean.shape != (len(FEATURES),)
            or self.scale.shape != self.mean.shape
            or not np.isfinite(self.mean).all()
            or not np.isfinite(self.scale).all()
            or np.any(self.scale <= 0)
        ):
            raise ValueError("Invalid grip model normalization.")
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
