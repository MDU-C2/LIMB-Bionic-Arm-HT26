"""Sensor fusion tools with optional training dependencies."""

from importlib import import_module

_EXPORT_MODULES = {
    "EMGSequenceDataset": "datasets",
    "load_standardize_splits": "datasets",
    "get_simple_lstm": "models",
    "SimpleLSTM": "models",
    "train_epoch": "training",
    "eval_model": "training",
}
__all__ = list(_EXPORT_MODULES)


def __getattr__(name):
    if name not in _EXPORT_MODULES:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    return getattr(import_module(f".{_EXPORT_MODULES[name]}", __name__), name)


