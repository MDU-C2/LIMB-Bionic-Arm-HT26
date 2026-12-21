# Grip fusion

Grip fusion identifies four hand phases from synchronized EMG and camera observations.

| Phase | Meaning |
| --- | --- |
| `open` | The hand is open. |
| `closing` | The fingers are moving toward a closed grip. |
| `closed` | The hand is holding a closed grip. |
| `opening` | The fingers are moving toward an open hand. |

## Input features and model

The feature builder reads the shared `fusion_events.jsonl` on the recorded trial clock. Every 100 ms it computes the mean and maximum of valid EMG activity in that interval. It adds the flexion angle and flexion velocity of the index, middle, ring, and little fingers from the latest valid camera observation. That observation may be up to 300 ms old. Each complete step has ten features.

The LSTM takes eight consecutive complete steps by default, covering 0.8 seconds. Missing features clear the sequence history. The final hidden state of the 32-unit LSTM passes through dropout during training and then a linear layer with one score per phase. Each training sequence inherits the reviewed phase at its final step. Features are standardized using training-set statistics, and the model is trained with Adam and cross-entropy loss. During replay, softmax converts the scores to probabilities and the highest one determines the predicted phase.

The checkpoint contains model weights, feature scaling, class and feature order, and sequence settings. Training and replay use the same feature and sequence logic. See [grip_fusion.py](grip_fusion.py) for the implementation.

## Labels and data

Use [grip_labels.json](grip_labels.json) to assign each recorded trial to one of `train`, `val`, or `test` and provide reviewed intervals. Times are seconds from trial start, inclusive at the start and exclusive at the end. Leave uncertain periods unlabelled. A trial with an empty interval list can be previewed and is skipped during training and evaluation. The training split needs usable sequences for all four phases.

```json
{
  "time_reference": "trial_start",
  "trials": [
    {
      "subject": "S05",
      "trial": "T009",
      "split": "train",
      "intervals": [
        {"start_s": 0.8, "end_s": 1.5, "phase": "open"},
        {"start_s": 1.5, "end_s": 1.9, "phase": "closing"}
      ]
    }
  ]
}
```

These times illustrate the format. Use reviewed intervals from your recordings. The feature builder needs preprocessed EMG and camera hand observations in `outputs/processed/<subject>/<trial>/fusion_events.jsonl`. The preview also reads raw EMG from `outputs/recordings/<subject>/<trial>/ble/emg.csv` when available. See the [package overview](../README.md) for environment setup.

## Run and inspect

Run `python Software/Sensor_Fusion/main.py` from the repository root and use options **1–4**. Menu training uses the manifest's training and validation splits. Test evaluates the saved checkpoint separately. Menu previews save a PNG in `outputs/grip_fusion_preview/` with EMG activity, finger angles, finger velocities, and the available predicted and reviewed phases. On Windows, use an activated AURORA environment so native DLLs are available. The plotting command runs model inference in a separate process.

Direct commands from the repository root:

```powershell
$grip = "Software/Sensor_Fusion/grip_fusion"
python -m Software.Sensor_Fusion.main grip inspect S05 T009 --manifest "$grip/grip_labels.json"
python -m Software.Sensor_Fusion.main grip train --manifest "$grip/grip_labels.json" --output "$grip/Trained_LSTM.pt" --skip-test --replace
python -m Software.Sensor_Fusion.main grip evaluate --manifest "$grip/grip_labels.json" --model "$grip/Trained_LSTM.pt" --split val
python -m Software.Sensor_Fusion.main grip evaluate --manifest "$grip/grip_labels.json" --model "$grip/Trained_LSTM.pt" --split test
python -m Software.Sensor_Fusion.main grip replay S05 T009 --manifest "$grip/grip_labels.json" --model "$grip/Trained_LSTM.pt"
python -m Software.Sensor_Fusion.main grip preview S05 T009 --manifest "$grip/grip_labels.json" --model "$grip/Trained_LSTM.pt" --output outputs/grip_fusion_preview/T009.png
```

`inspect` writes feature rows and sequence readiness as CSV to stdout. `replay` writes predicted phases, their probabilities, and reviewed labels when supplied. Rows can have blank predictions while the window fills or after missing data. Redirect stdout to save either CSV. Use `--processed-root` for alternative preprocessed data and `--recordings-root` on `preview` for alternative raw recordings.

## Further development

- Assess generalization with held-out participants and sensor mountings, and compare per-phase accuracy and transition timing.
- Test short camera gaps and compare ways to maintain predictions when a feature stream briefly drops out.
- Measure inference latency before connecting the existing feature and predictor classes to a live stream.
