# Sensor fusion

This package turns preprocessed AURORA recordings into grip-phase predictions and 3D arm trajectories. Both workflows read the same time-ordered sensor export through [load_preprocessed.py](load_preprocessed.py).

## Workflows

| Folder | What it contains |
| --- | --- |
| [Grip fusion](grip_fusion/README.md) | Trains a PyTorch LSTM to recognize **open**, **closing**, **closed**, and **opening**. The model uses short sequences of EMG activity and camera-derived finger angles and velocities. This folder contains the classifier, the reviewed label manifest, and the saved model when available. |
| [Trajectory fusion](trajectory_fusion/README.md) | Estimates 3D shoulder, elbow, and wrist positions with an event-driven EKF. IMU orientation changes predict segment motion between camera observations, while the camera anchors the shoulder and corrects the arm pose. This folder contains calibration, filtering, CSV export, and GIF rendering. |

## Run the menu

Use the AURORA Python environment from the repository root. Grip training, validation, testing, and model-backed preview use PyTorch. The repository provides this environment setup:

```powershell
python -m pip install -r requirements-training.txt
python Software/Sensor_Fusion/main.py
```

For Trajectory Preview or a Grip preview without a model, NumPy, SciPy, Matplotlib, and Pillow are sufficient. The project's plotting extra installs these dependencies through AURORA and Matplotlib:

```powershell
python -m pip install -e ".[plots]"
```

| Menu option | What to select | Result |
| --- | --- | --- |
| **1. Grip: Train** | Enter a positive epoch count. | Trains from `grip_labels.json`, reports validation metrics when available, and replaces `grip_fusion/Trained_LSTM.pt` after successful training. |
| **2. Grip: Validate** | Uses the saved model and the manifest's `val` split. | Prints loss, accuracy, and per-class results in the terminal. |
| **3. Grip: Test** | Uses the saved model and the manifest's `test` split. | Prints test results in the terminal. |
| **4. Grip: Save Preview** | Choose subject, then trial from the label manifest. | Saves a PNG in `outputs/grip_fusion_preview/`. A saved model adds phase predictions. |
| **5. Trajectory: Preview** | Choose subject, then a preprocessed trial. | Saves a CSV and an eight-second 3D GIF in `outputs/trajectory_fusion_preview/` and opens the GIF in the default browser. Calibration is selected automatically. |
| **6. Trajectory: Export** | Choose subject, then a preprocessed trial. | Saves the EKF event stream, uniformly sampled 3D segments, and export metadata in `outputs/Trajectory_estimation/`. |

## Data locations

- Run [Preprocessing](../Preprocessing/README.md) first. Both workflows expect `outputs/processed/<subject>/<trial>/fusion_events.jsonl`. Train, validate, and test additionally need reviewed Grip intervals for the requested split.
- Grip Preview uses `outputs/recordings/<subject>/<trial>/ble/emg.csv` when available to overlay raw EMG. Trajectory Preview uses the processed events for estimation and can read `trial.json` from the sibling recordings tree to identify trials from the same sensor mounting.
- For a custom processed root, run `python -m Software.Sensor_Fusion.main grip menu --processed-root PATH`. The loader also accepts an absolute path via `AURORA_PROCESSED_ROOT`. The [Grip guide](grip_fusion/README.md) and [trajectory guide](trajectory_fusion/README.md) list direct commands and their output options.
