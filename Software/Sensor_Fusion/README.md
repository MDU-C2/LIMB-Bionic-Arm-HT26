# Hand phase classification

Start in `main.py` for the terminal menu, `load_preprocessed.py` for the shared
recording reader, and `grip_fusion.py` for the full GRIP workflow. A future
trajectory-fusion module can use the same recording reader and command-line
entry point.

Read AURORA preprocessing exports from the repository root:

```powershell
python Software/Sensor_Fusion/load_preprocessed.py S100 T024
```

The loader reads `outputs/processed/<subject>/<trial>/fusion_events.jsonl`.
Recording and signal processing are handled elsewhere in AURORA.

## Terminal menu

From `Software/`, run `python Sensor_Fusion/main.py`. From the repository
root, run `python -m Software.Sensor_Fusion.main grip menu`.

The menu uses the split and labels in `grip_labels.json` and stores
the current model in `Software/Sensor_Fusion/Trained_LSTM.pt`. Enter the number
of epochs when starting training. A successful run replaces the current model.
Validation runs during training. The test option evaluates the saved model
separately.

For preview, pick a trial from the numbered list. The PNG is saved under
`outputs/grip_fusion_preview/`. The `--manifest` and `--model` options can
override the menu defaults.

The equivalent direct commands are:

```powershell
python -m Software.Sensor_Fusion.main grip train --manifest path/to/manifest.json --output Software/Sensor_Fusion/Trained_LSTM.pt --skip-test
python -m Software.Sensor_Fusion.main grip evaluate --manifest path/to/manifest.json --model Software/Sensor_Fusion/Trained_LSTM.pt --split val
python -m Software.Sensor_Fusion.main grip evaluate --manifest path/to/manifest.json --model Software/Sensor_Fusion/Trained_LSTM.pt --split test
```

## Inspect, train and replay

Run these commands from the repository root in the AURORA Python environment.
Training and replay use the dependencies in `requirements-training.txt`.

```powershell
python -m Software.Sensor_Fusion.main grip inspect S100 T024
python -m Software.Sensor_Fusion.main grip inspect S100 T024 --manifest grip_labels.json
python -m Software.Sensor_Fusion.main grip train --manifest grip_labels.json --output Software/Sensor_Fusion/Trained_LSTM.pt
python -m Software.Sensor_Fusion.main grip replay S100 T024 --model Software/Sensor_Fusion/Trained_LSTM.pt --manifest grip_labels.json
```

`inspect` writes one CSV row per time step with features, sequence readiness and
the optional reference label. `nan` marks an unavailable feature. `replay`
writes the predicted phase, its softmax probability and the optional reference
label. A blank prediction means the sequence is still warming up or a sensor
measurement is missing. Both commands can be redirected to CSV files for review.

## Debug preview

```powershell
python -m Software.Sensor_Fusion.main grip preview S100 T024
python -m Software.Sensor_Fusion.main grip preview S100 T024 --model Software/Sensor_Fusion/Trained_LSTM.pt --manifest grip_labels.json --output outputs/grip-preview/T024.png
```

The four panels share seconds from trial start. The top panel overlays the raw
ADC samples from the recording with processed EMG activity from the export,
using separate vertical scales. The camera panels show exported curl and
curl velocity at the observed frame times. The bottom panel shows the LSTM
class when a checkpoint is provided, with gaps for unavailable predictions.
A manifest adds reviewed class intervals. Use `--processed-root` and
`--recordings-root` for custom locations. The shared time origin uses the
recorded clock mapping.

On Windows, run the preview from an activated AURORA environment so its native
DLLs are on the search path. The preview calls replay in a separate process to
keep PyTorch and Matplotlib's OpenMP runtimes apart.

## Reviewed intervals

Create a JSON manifest with a `trials` list. Give each trial its subject, trial
identifier, split and reviewed intervals. Times are seconds from trial start,
the same reference as `time_s` in the export. An interval includes its start
and excludes its end. Leave uncertain periods outside the intervals.

An entry with `"intervals": []` is a draft. It appears in the preview menu
and is skipped by training and evaluation. Fill in the observed phase
intervals when the recording has been reviewed.

```json
{
  "time_reference": "trial_start",
  "trials": [
    {
      "subject": "S100",
      "trial": "T024",
      "split": "train",
      "intervals": [
        {"start_s": 0.8, "end_s": 1.5, "phase": "open"},
        {"start_s": 1.5, "end_s": 1.9, "phase": "closing"},
        {"start_s": 1.9, "end_s": 3.0, "phase": "closed"},
        {"start_s": 3.0, "end_s": 3.4, "phase": "opening"}
      ]
    }
  ]
}
```

The times above illustrate the format. Replace them with reviewed times from
your trials. Assign whole trials to `train`, `val` or `test`. The training
split must contain usable sequences for all four phases. Add separate trials
in `val` and `test` for held-out results. Each trial can appear once.

## Features and model

`grip_fusion.py` combines the mean and maximum of valid EMG activity in each
100 ms interval with curl and curl velocity for four fingers. It uses the
latest tracked camera observation available at the endpoint, up to 300 ms old.
These settings are starting values. A sequence contains eight consecutive
complete frames by default. A missing measurement resets the history.

The same feature and history logic feeds training and replay. Use
`GripFeatures.push(event)` followed by `GripPredictor.predict(frame)` for each
emitted frame when integrating a live source later. Use a fresh builder and
call `GripPredictor.reset()` for a new trial or a restarted sensor timeline. The
checkpoint stores the trained weights, scaling fitted on the training data,
class and feature order, and feature and sequence settings.
