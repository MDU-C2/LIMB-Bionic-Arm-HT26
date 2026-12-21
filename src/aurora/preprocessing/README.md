# AURORA – Preprocessing
## Overview

Preprocessing converts recorded **EMG, IMU and camera data** into filtered sensor states. In Control Center, choose a saved trial in **Review** and click **Preprocess selected trial**. This runs offline on the PC.

```text
EMG + 2 IMUs (BLE) ─┐
                    ├── Preprocessing ──> Sensor states ──> Future sensor fusion
Camera (OAK-D Lite) ┘
```

## File Functions

| File | Purpose |
|---|---|
| `main.py`                     | Selects trials, runs preprocessing, displays plots and saves results. |
| `filters.py`                  | Filters EMG and IMU signals and provides reusable EMA filtering.      |
| `vision.py`                   | Processes arm positions, joint angles and finger tracking.            |
| `sensor_state.py`             | Defines the output data structures shared with future sensor fusion.  |
| `reconstruct_timestamps.py`   | Reads the recording clock, measures gaps and defines the trial window. |
| `load_preprocessed.py`        | Reads the time-ordered export for downstream analysis. |


## Preprocessing

**EMG**
- Subtracts a baseline, estimates muscle activity using absolute deviation and smooths it with EMA.
- Checks timestamps and invalid measurements; optional normalization and activation thresholds require calibration.

**IMU (two sensors)**
- Corrects gyroscope bias and smooths acceleration and angular velocity with EMA.
- Checks timestamps and saturation; orientation is estimated in the sensor frame.

**Camera**
- Validates and smooths shoulder, elbow and wrist 3D positions with EMA.
- Smooths finger-bending estimates and flags lost tracking; grip closure requires open/closed-hand calibration.

## How to Run

Install plotting support if needed: `python -m pip install matplotlib`
From the project root, run:

```bash
python -m aurora.preprocessing.main
```
| Menu | Action |
|---|---|
| **1. Preview EMG + IMU**      | Compare raw and filtered EMG, acceleration and gyroscope signals for both IMUs. |
| **2. Preview camera**         | Compare raw/filtered shoulder, elbow and wrist XYZ, inspect finger curl and tracking validity. |
| **3. Preview IMU orientation** | Show roll, pitch and yaw for each IMU. |
| **4. Process one recording**  | Select a subject/trial and save processed data, plots and a summary. |
| **5. Process all recordings** | Process all discovered trials and save their outputs. |
| **6. Exit**                   | Close the program. |

Camera XYZ preview is shown as **displacement from the first valid point (cm)** in the updated local plotting code; saved 3D positions remain in metres.

## Technical Information
### Folder structure
```text
project/
├── src/aurora/preprocessing/
│   ├── main.py
│   ├── filters.py
│   ├── vision.py
│   └── sensor_state.py
└── outputs/
    ├── recordings/SXX/TXXX.../
    │   ├── ble/emg.csv, imu.csv
    │   └── camera/pose.json
    └── processed/SXX/TXXX.../
```

### Input → output

|       Input       |                   Processed output                                |
|-------------------|-------------------------------------------------------------------|
| `ble/emg.csv`     | `EMGState`: muscle activity, validity and optional activation.    |
| `ble/imu.csv`     | `IMUState` per sensor: filtered acceleration/gyro and validity.   |
| `camera/pose.json`| `CameraState`: arm positions/angles and finger tracking.          |

The program saves the processed CSVs, the full `preprocessing_events.jsonl`,
`fusion_events.jsonl`, `summary.json` and preview PNGs where data is available.
The fusion export orders events on the recorded trial clock and includes
validity by source. The summary records timing gaps and window coverage.
Physical synchronization requires an independent reference. Camera data is optional.

### Offline fusion and simulated playback

In **Diagnostics**, run **Preprocess saved trial** and then **Fuse preprocessed trial**.
Select the folder containing the processed files. Each analysis writes a new directory
outside the input folder and records its results in `fusion_summary.json`.

- **arm** uses Jonas Gerne's kinematic EKF and both IMUs. It fits the alignment on
  the selected trial for preview only. Inspect `trajectory_events.csv` and
  `trajectory_uniform.csv`. Invalid spans split the motion. **Play DMP trajectory**
  can open each `segment_NNN` folder with at least ten usable samples.
  The mapper converts OAK-D Z toward the lens to positive depth. Playback fits the
  recorded duration unless an explicit `timing.json` overrides it. Simulation speed
  limits can still lengthen playback.
- **filters** runs Antonia Sofia Juric's offline adaptation of Oscar Ågren's HT25
  complementary filter and EKF. IMU 0 tracks the forearm and IMU 1 the upper arm.
  The result is `fused_state.csv`. With both IMUs and subject/trial metadata,
  `processed.zip` contains one trial for V11 inspection. Check the eligibility
  result in Activity. V11 uses the camera columns and checks IMU coverage.
  Filter position estimates lack validated alignment. A single trial cannot
  supply independent training, validation and test participants.
- **grip** writes EMG activity and finger features to `grip.csv` using Jonas's
  feature windows. Missing data resets the sequence. Phase and confidence
  stay empty unless you supply a compatible trained PyTorch grip checkpoint.

These analyses use saved files only. They neither connect to Orin nor issue motor commands.

### Important settings and code changes
- `main.py`: input/output paths, preview menu and temporary calibration window (`PREVIEW_CALIBRATION_S = 0.5`).
- `filters.py`: `EMGConfig` (activity smoothing, timestamp gaps) and `IMUConfig` (EMA smoothing, timestamp gaps).
- `vision.py`: `VisionConfig` (position/finger smoothing, visibility and outlier limits).
- `sensor_state.py`: add/change fields passed to future fusion; update the corresponding processor at the same time.
- All processing uses timestamps in **nanoseconds**; IMU acceleration is in **g**, gyro in **°/s**, camera positions in **m**.

### Current limitations:
Calibration uses a provisional initial recording window, sensor streams are not yet fully synchronized into combined `SensorState` packets, and the program does not perform sensor fusion or live acquisition. For trials where camera pose and observation counts differ, ensure the local `vision.py` matches records by timestamp rather than list index.

## Debugging & Calibration

### Completed
- [x] **EMG Timing:** Fixed sample timestamp reconstruction. No sample time gaps reported in the latest test.
- [x] **EMG Preprocessing:** 0.5 s baseline, absolute deviation and 50 ms EMA. Continuous muscle activity without binary classification.
- [x] **IMU Mapping:** For the validation recordings, `sensor=0` was forearm and `sensor=1` was upper arm. The preprocessing tool displays recorded IDs.
- [x] **IMU Calibration:** Gyroscope bias correction using the first 0.5 s. Acceleration retains gravity.
- [x] **IMU Filtering:** Reviewed EMA filtering and gyroscope saturation handling.
- [x] **Camera Coordinates:** Verified XYZ coordinate convention, units and negative Z-values.
- [x] **Camera Timing:** Reviewed RGB/depth timestamp matching and frame handling.
- [x] **Camera Position Filtering:** Reviewed XYZ smoothing, validity checks and position-jump handling.

### Remaining
- [ ] **EMG Quality:** Further validate electrode placement, signal variability and movement artifacts across participants.
- [ ] **IMU Orientation:** Implement orientation estimation and verify sensor-to-arm alignment.
- [ ] **Camera Depth:** Investigate systematic Z-axis jumps in raw stereo depth measurements.
- [ ] **Finger Tracking:** Validate finger curl, EMA smoothing and tracking loss caused by occlusion.
- [ ] **Grip Calibration:** Establish open/closed reference values and validate grip estimation.
- [ ] **Synchronization:** Validate BLE/camera timing, sampling rates and processing delays.
- [ ] **Sensor Fusion:** Combine processed EMG, IMU and camera data to estimate arm movement and hand states.
- [ ] **Final Validation:** Test several recordings, tune parameters and verify real-time performance on Jetson AGX Orin.


## Preprocessing V1 – Validation Status

**Dataset:** S100, 30 analyzed recordings (8 seconds each).
**Sensors:** EMG, 2 IMUs, OAK-D Lite.

### EMG Validation – Completed (V1)

- [x] **Baseline Stability:** Stable resting EMG activity in T004–T006.
- [x] **Muscle Activation:** Clear EMG response during hand contractions in T007–T009.
- [x] **Sampling & Data Integrity:** Approximately 4000 Hz with nearly all samples valid.
- [x] **Filtering Response:** EMA smoothing validated using T007–T009 and T023–T028. Estimated filtering lag of approximately 10–30 ms.
- [x] **Movement Artifacts:** Evaluated arm movements in T010–T012 and additional movement recordings. T010 showed an unusually large signal deviation. Accepted for V1 with limitations; artifact suppression is not fully validated.

**Conclusion:** EMG preprocessing is accepted for V1. Current filtering parameters are retained.
**Known limitation:** Large EMG deviations during arm movements may be caused by electrode movement, cable displacement, or muscle activation. These effects have not been independently distinguished. Revisit if they affect grip detection or downstream processing.


### IMU Validation – Completed (V1)

- [x] **Stationary Baseline:** Validated using T001–T003. Both IMUs show low gyroscope noise, stable acceleration near 1 g, and less than 0.2° maximum orientation deviation.
- [x] **Orientation Algorithm:** Synthetic orientation tests passed. Quaternion estimates remained normalized and valid during the analyzed recordings.
- [x] **Mounted Stability:** Validated using T004–T006. Maximum observed orientation deviation was approximately 1.8°.
- [x] **Controlled Rotation:** Evaluated T013–T018. The estimated rotations were consistent with manually performed approximately 90° movements.
- [x] **Orientation Recovery:** Evaluated T013–T018. T015, T017, and T018 showed approximately 3–6° start-to-end orientation differences.
- [x] **Dynamic Filtering:** Evaluated T010–T018 and T029–T031. EMA smoothing reduced stationary noise while preserving the main motion dynamics.

**Conclusion:** IMU preprocessing is accepted for V1. Current filtering and orientation estimation parameters are retained.
**Known Limitations:**
- Rotation accuracy has not been verified against a calibrated angular reference.
- Start-to-end differences may include incomplete physical return to the initial position.
- Absolute yaw may drift without a heading reference.
- Sensor orientation is expressed in the local IMU reference frame, not an anatomically calibrated arm frame.
- Exact dynamic filter latency has not been quantified.



### Camera – Arm Tracking & Depth
- [x] **Stationary Arm Tracking:** T004–T006 show stable tracking with 100% valid arm observations.
- [x] **Subpixel OFF Baseline:** Collected reference recordings T019–T021.
- [ ] **Subpixel ON Comparison:** Record equivalent trials with `setSubpixel(True)` and compare depth resolution, stability and FPS.
- [ ] **Depth Quantization:** Analyze discrete Z-axis levels and depth jumps in the existing recordings.
- [ ] **Shoulder Stability:** Examine shoulder displacement during T010–T018 and T029–T031.
- [ ] **Arm Segment Lengths:** Investigate inconsistent shoulder–elbow and elbow–wrist lengths during movement.
- [ ] **Camera Distance Accuracy:** Validate absolute depth against known physical distances.
- [ ] **Camera Performance:** Investigate the approximately 6–7 Hz processed observation rate and possible frame drops.

### Camera – Hand & Grip Tracking
- [x] **Hand Movement Recordings:** Collected OPEN/CLOSE trials T023–T025.
- [x] **Object Grip Recordings:** Collected OPEN/GRIP trials T026–T028.
- [ ] **Finger Curl:** Analyze raw and filtered finger angles during opening, closing and gripping.
- [ ] **Grip Calibration:** Extract OPEN/GRIP reference values and validate normalized grip closure.
- [ ] **Tracking Occlusion:** Examine tracking loss and recovery while gripping the cup.
- [ ] **Finger EMA:** Verify filtering response and stability during finger movements.

### Synchronization & Data Integrity

- [x] **Common Time Reference:** Trial-based timestamp alignment implemented in preprocessing.
- [x] **Recording Processing:** All 30 known trials processed and analyzed.
- [x] **IMU & EMG Sampling:** Basic sampling-rate and timestamp checks completed.
- [ ] **EMG Timestamp Anomalies:** Investigate seven isolated non-increasing timestamp events.
- [ ] **Camera Timing:** Investigate low observation rates, variable frame intervals and missing observations.
- [ ] **Physical Synchronization:** Verify relative timing accuracy between EMG, IMU and camera using identifiable events.

### Final Preprocessing Validation

- [ ] **Review Dynamic Recordings:** Investigate flagged IMU and camera measurements.
- [ ] **Parameter Tuning:** Adjust filters only where validation results demonstrate a need.
- [ ] **Final Evaluation:** Document measurement accuracy, limitations and suitability for Sensor Fusion.

### Remaining Physical Tests
- [ ] **IMU Mounting Orientation:** Repeat controlled rotations with different mounting orientations and validate sensor-to-arm alignment.
