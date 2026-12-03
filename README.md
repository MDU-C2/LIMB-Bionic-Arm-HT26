# AURORA

AURORA is a student project at [Mälardalen University](https://www.mdu.se/)
with the aim of developing a bionic arm for the rehabilitation of stroke
survivors. The project continues the work started in LIMB. This repository
contains the sensor firmware, recording tools, arm simulation and movement
training code.

## Platforms used

The current setup uses an ESP32-C3-Zero to read EMG and two LSM6DSO32 IMUs,
an OAK-D camera to track arm movement, and a PC to run the app and PyBullet
simulation. The ESP32 sends sensor data over Bluetooth Low Energy. The camera
connects to the PC by USB.

## Running the program

On Windows, run `Setup.bat` for the first setup, then use `Start.bat` to open
the app offline. Setup installs all app packages, checks the pose models and builds
firmware; it needs internet. See the
[setup notes](scripts/README.md) for direct launching and the macOS/Linux scripts.

Follow the [workflow guide](docs/workflow-guide.md) to connect and inspect,
prepare/calibrate, record or control, then review, process and export.
Advanced Tools contains optional training, DMP/manual joints, diagnostics and firmware.
See [architecture](docs/architecture.md) for code ownership and development conventions.

## Offline preprocessing and fusion data

The offline tools read recorded BLE data from `ble/emg.csv` and `ble/imu.csv`,
with optional camera data from `camera/pose.json`. Run these commands from the
repository root. The explicit paths keep the data under the root-level `outputs/`.

```powershell
python Software/Preprocessing/main.py --recordings outputs/recordings --output outputs/processed
python Software/Preprocessing/test_preprocessing.py -v
```

In the preprocessing menu, **1** previews EMG and both IMUs, **2** previews camera
landmarks, finger curl and finger velocity, and **3** previews IMU orientation.
Choose **4** to export one trial or **5** to export all recordings.

| Signal | Current processing |
|---|---|
| EMG | Estimate a baseline from the first 0.5 s, take the absolute deviation, then apply an EMA with a 50 ms time constant at the nominal 4 kHz sample rate. |
| IMU | Estimate gyro bias from the first 0.5 s and apply an EMA with `α = 0.20` to acceleration and gyro. Estimate a quaternion from sensor coordinates to a gravity-aligned frame with arbitrary heading. |
| Camera arm | Smooth 3D landmarks with `α = 0.20`. The default `limited` mode uses a shoulder reference from the first second and a 5 cm output radius. It flags bounded or substituted estimates and recomputes elbow flexion from the processed geometry. |
| Camera hand | Smooth per-finger curl with `α = 0.50` and calculate its rate of change in degrees per second from the camera timestamps. Velocity is unavailable until there are two usable observations. |

### Input to sensor fusion

Each export goes to `outputs/processed/<subject>/<trial>/`. The CSV files and
`preprocessing_events.jsonl` retain the processed states and their recorded
timestamps. `fusion_events.jsonl` contains time-ordered sensor events with a
shared, trial-relative `time_s` and validity flags. `summary.json` reports the
coverage and gaps for each source and whether physical sync has been verified.

- **Grip fusion** uses EMG activity and the camera's per-finger curl and velocity.
- **Trajectory fusion** uses IMU0 on the forearm, IMU1 on the upper arm, and the
  camera's filtered arm positions and angles. Check the camera arm's validity
  and shoulder provenance when using those estimates.

The loader reads this export and prints coverage by sensor. Select a subject and
trial that you exported in the preprocessing menu.

```powershell
python Software/Sensor_Fusion/load_preprocessed.py S100 T024 --processed-root outputs/processed
```

After exporting, run the consolidated validation suite to generate CSV reports
and plots. Replace `S100` with the subject you want to inspect.

```powershell
python Software/Preprocessing/validate_preprocessing.py all --subject S100 --recordings outputs/recordings --processed outputs/processed --output outputs/validation
```

See the [preprocessing guide](Software/Preprocessing/README.md) for individual
checks, filter comparisons, export fields and calibration limitations.

## Before recording

For the Grove EMG Detector cable with white wires and red, black and white snap heads:

| Lead | Electrode placement for grip |
| --- | --- |
| Red | Reference on a bony area near the elbow, away from the measured muscle. |
| Black | Palm-facing forearm, over the muscle that firms when making a fist. |
| White | Same muscle, a few centimetres towards the wrist from the black electrode. |

Keep black and white in line along the muscle without overlapping the pads.
Use clean, dry skin. These colours apply to this cable; see
[Seeed's placement and cable diagrams](https://wiki.seeedstudio.com/Grove-EMG_Detector/#hardware-installation).
Use battery power and BLE with USB and chargers disconnected while wearing electrodes.

In **Record**, connect camera + BLE and run **Calibrate subject** before the first
trial. This includes IMU zeroing, mounting movements and EMG rest/grip calibration.
See the [recording guide](docs/recording-guide.md#before-the-first-trial) for the
still pose and when to repeat calibration.

## Structure of repository

The main folders are:

- [`scripts/`](scripts/README.md): setup and sensor checks.
- [`src/aurora/gui/`](src/aurora/gui/README.md): the desktop app.
- [`src/aurora/sensors/`](src/aurora/sensors/README.md): sensor input, camera tracking and fusion.
- [`src/aurora/recording/`](src/aurora/recording/README.md): sensor and camera recording, grip trials and EMG processing.
- [`src/aurora/simulation/`](src/aurora/simulation/README.md): the arm simulation and playback.
- [`src/aurora/ml/`](src/aurora/ml/README.md): movement profiles and EMG classifiers.
- `Software/Preprocessing/` contains the offline processing tools, previews,
  export, validation and tests. [Preprocessing guide](Software/Preprocessing/README.md)
- `Software/Sensor_Fusion/` contains the reader for preprocessing exports.
  [Export reader](Software/Sensor_Fusion/load_preprocessed.py)
- [`firmware/`](firmware/README.md): programs running on the ESP32-C3.
- [`data/`](data/README.md): inherited movement recordings, kept separately.
- [`docs/`](docs/README.md): setup, recording and simulation guides.
- [`tests/`](tests/README.md): software checks.

Bundled models are in `artifacts/models/`. New recordings, training runs and
generated files go in `outputs/`, which is ignored by Git.
