# AURORA – Preprocessing
## Overview

Preprocessing converts recorded **EMG, IMU and camera data** into filtered, structured sensor states for future sensor fusion and Learning from Demonstration (LfD). The current version runs **offline on recorded trials**; real-time execution on the Jetson AGX Orin is planned.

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
| `reconstruct_timestamps.py`   | Reads the shared time reference and checks sample timestamps. |
| `validate_preprocessing.py`   | Runs quality reports, camera checks and filter comparisons. |
| `test_preprocessing.py`       | Runs preprocessing regression tests. |


## Preprocessing

**EMG**
- Subtracts a baseline, estimates muscle activity using absolute deviation and smooths it with EMA.
- Checks timestamps and invalid measurements; optional normalization and activation thresholds require calibration.

**IMU (two sensors)**
- Corrects gyroscope bias and smooths acceleration and angular velocity with EMA.
- Checks timestamps and saturation; orientation is estimated with a gravity-corrected quaternion and unreferenced heading.

**Camera**
- Validates and smooths shoulder, elbow and wrist 3D positions with EMA.
- Smooths finger-bending estimates and flags lost tracking; grip closure requires open/closed-hand calibration.

## How to Run

Install plotting support if needed with `python -m pip install matplotlib`.
Run the examples from the repository root with explicit data paths to use
the root-level `outputs/` directory.

```bash
python Software/Preprocessing/main.py --recordings outputs/recordings --output outputs/processed
```
| Menu | Action |
|---|---|
| **1. Preview EMG + IMU**      | Compare raw and filtered EMG, acceleration and gyroscope signals for both IMUs. |
| **2. Preview camera**         | Compare raw/filtered shoulder, elbow and wrist XYZ, inspect finger curl, its velocity and tracking validity. |
| **3. Preview IMU orientation** | Inspect the estimated orientation of both IMUs. |
| **4. Process one recording**  | Select a subject/trial and save processed data, plots and a summary. |
| **5. Process all recordings** | Process all discovered trials and save their outputs. |
| **6. Exit**                   | Close the program. |

Camera XYZ preview is shown as **displacement from the first valid point (cm)** in the updated local plotting code; saved 3D positions remain in metres.

The EMG/IMU preview and its saved PNG default to the shared timestamp interval
of EMG, IMU0 and IMU1. Time zero is the latest first valid sample. The figure
shows only recorded points in the overlap and displays the trial-time bounds in
its title. Internal gaps stay visible. To see the full trial clock and any
negative times, add `--emg-imu-time-axis trial` to the launch command.
CSV and JSONL exports retain the recorded timestamps in nanoseconds.

## Technical Information
### Folder structure
```text
project/
├── Software/
│   ├── Preprocessing/
│   └── Sensor_Fusion/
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

The program saves `emg_processed.csv`, `imu_sensor_0_processed.csv`, `imu_sensor_1_processed.csv`, `camera_processed.csv`, `preprocessing_events.jsonl`, `summary.json` and preview PNGs where data is available. **Raw recordings are not overwritten.** Camera data is optional.

### Input for Sensor Fusion

Menu choices **4** and **5** also export `fusion_events.jsonl`. Read the records
in order and use their `time_s` directly. It is measured from the shared trial
start for EMG, both IMUs and camera. Each record includes `source`, the original
`timestamp_ns`, the processed `state` and a `valid` flag. For camera records
the flag means at least one of arm or hand tracking is usable. Check the
individual flags in the camera state for the measurements your fusion uses.
The hand state contains filtered `finger_curl` in degrees and
`finger_curl_velocity` in degrees per second, calculated using the elapsed time
between camera observations. Positive velocity means increasing flexion.
Missing entries mean there is no usable previous observation, including the
first frame after lost tracking or a long gap. The normalized `grip_velocity`
is a different field and still requires open/closed grip calibration.

The export includes only samples in the protocol window, including 0 and 8 s
for an eight-second trial. Older trials use the recorded stop, or the last
recorded sample when stop metadata is absent. `summary.json` under
`fusion_input` records the window, source coverage, valid sample counts and gaps.
The export retains each device's native cadence and contains no samples where
data were absent. Fuse or interpolate only within intervals you judge usable.

Complete EMG captures with a known trial window are mapped to that window when
their receipt times cover both edges and their sample duration agrees with the
window. The same affine mapping is used in the processed CSV and fusion export,
keeping relative sample spacing and recording the input timestamp per sample.
`summary.json` records the mapping under `timing.emg.trial_window_alignment`.
Partial or restarted captures retain their existing sample timestamps. The
value `physical_sync_verified: false` means the relative sensor timing lacks
an independently verified reference.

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
- [x] **IMU Mapping:** Verified `sensor=0` = Wrist/Forearm and `sensor=1` = Shoulder/Upper Arm.
- [x] **IMU Calibration:** Gyroscope bias correction using the first 0.5 s. Acceleration retains gravity.
- [x] **IMU Filtering:** Reviewed EMA filtering and gyroscope saturation handling.
- [x] **Camera Coordinates:** Verified XYZ coordinate convention, units and negative Z-values.
- [x] **Camera Timing:** Reviewed RGB/depth timestamp matching and frame handling.
- [x] **Camera Position Filtering:** Reviewed XYZ smoothing, validity checks and position-jump handling.

### Remaining
- [ ] **EMG Quality:** Further validate electrode placement, signal variability and movement artifacts across participants.
- [ ] **IMU Alignment:** Verify sensor-to-arm alignment.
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

## Configurable shoulder stabilization

The camera pipeline matches RGB and stereo depth using device timestamps. Depth is
the median of valid values in a 3 × 3 pixel patch about each 2D landmark. Camera
intrinsics project these measurements into metres (`Z = −depth` for the recorded
coordinate convention). Missing depth or insufficient visibility can exclude a
landmark. The existing per-landmark EMA normally rejects jumps >25 cm relative to
the previous accepted raw point, and reinitializes after three rejected jumps.
That reacquisition rule can also admit a persistent depth error.

Run the regular preprocessing menu with a shoulder mode and, if needed, explicit
recording and export directories.

```powershell
python Software/Preprocessing/main.py --help
python Software/Preprocessing/main.py --recordings outputs/recordings --output outputs/processed
python Software/Preprocessing/validate_preprocessing.py shoulder --recordings outputs/recordings --output outputs/validation/shoulder --subject S100
```

- `limited` is the default, with a 5 cm radius in 3D around the reference.
  Use `--shoulder-limit 0.10` in `main.py` or `--limit 0.10` in the
  shoulder validator to compare with a 10 cm radius.
  For repeated, similar measurements just outside the limit, an input tolerance
  of 2 cm allows a reduced displacement inside the sphere. The existing EMA
  smooths the transition. Isolated or larger outliers move the EMA toward the
  reference. Without a reference the shoulder position is unavailable.
  Use `--shoulder-boundary-tolerance 0` for strict rejection in `main.py` or
  `--boundary-tolerance 0` in the shoulder validator.
- `original` uses the ordinary point filter for inspection and comparison.
- `fixed` uses the reference as the output shoulder position throughout the trial.
  It still records raw measurements, rejected deviations and persistent changes.

The reference uses the coordinate-wise median of a consistent majority of valid
shoulder measurements in the first second of matched camera frames, with at least
three inliers. Start that window while the participant is stationary. Fixed
falls back to original behavior when a reference cannot be estimated. Three
consecutive above-threshold frames flag a persistent deviation for review.
Persistent deviations can be genuine translation or tracking error. The reference
stays fixed within a trial. The default 5 cm radius is a working assumption for seated
demonstrations. It does not establish which individual jumps come from
tracking error.

`ArmPoseState` includes the raw position, reference, distance from reference and
measurement, rejection, substitution and persistence flags. `arm.valid` means
that a full geometry estimate is available. Fusion can use the separate flags to
decide how much weight to give the shoulder. Elbow and wrist position filters are
independent of shoulder mode. Stabilized modes calculate elbow flexion from the
processed shoulder, elbow and wrist on every usable frame. This gives the angle
the same geometric basis before, during and after a substitution.
`elbow_angle_raw` preserves the recorded estimate and `elbow_angle_source`
identifies `camera_pose`, `filtered_geometry`, `bounded_shoulder` or
`substituted_shoulder`. The shoulder flag `shoulder_bounded` identifies frames
where a reduced displacement was used.
The validation plots and CSV compare angle availability and segment lengths.

## EMA parameter sweeps

```powershell
python Software/Preprocessing/validate_preprocessing.py filters --recordings outputs/recordings --output outputs/validation/filter_comparison --subject S100
python Software/Preprocessing/validate_preprocessing.py filters --recordings outputs/recordings --output outputs/validation/filter_comparison --interactive
python Software/Preprocessing/validate_preprocessing.py filters --recordings outputs/recordings --output outputs/validation/filter_comparison --subject S100 --emg T007 T023 T026 --imu T001 T013 T016
```

The six figures and `filter_metrics.csv` are written under
`outputs/validation/filter_comparison/`. Reprocessing uses the same raw samples,
time stamps and first 0.5 s calibration for every setting. The default EMG
`tau = 0.05 s` and IMU `alpha = 0.20` are highlighted. The gyro and acceleration
plots show XYZ for both IMUs. Each alpha independently recomputes quaternions.
Orientation comparisons use angular distance within the first continuous
orientation segment. A gap or saturation can reinitialize heading. The CSV
reports final orientation relative to the initial value only when that segment
reaches the end.

First-window noise metrics assume a still start. The EMG active-period proxy is
derived once from the unfiltered envelope and uses identical times in every
sweep. It has no ground-truth contraction labels. Peak attenuation compares
99th percentiles. The relative delay is the best correlation on overlapping
populated bins between raw and filtered signals. Do not interpret that delay as
physiological latency or use it to synchronize EMG to IMU. The manual rotations
show repeatability and filter response. Angular accuracy needs a calibrated reference.

The branch includes one continuous older BLE session for testing when the
three labeled trials are unavailable. `--ble-capture DIRECTORY` generates three
windows from that one session. The source has substantial ADC clipping and the
windows have no movement labels.

For three distinct recordings per stream, use the historical Hardware Test
serial CSVs. The adapter keeps the recorded device ticks, converts IMU values
from mg and mdps, and uses the observed EMG sampling rate to calculate its EMA
coefficient. The selected files use 400 Hz EMG and approximately 31–88 Hz IMU.
Their movement labels and acquisition-time filtering are unverified, so treat
these comparisons as descriptive rather than as S100 validation.

```powershell
$legacy = 'Software/Human_Arm/Hardware Test/recordings'
python Software/Preprocessing/validate_preprocessing.py filters `
  --hardware-test-emg "$legacy/recording_2026-10-04_21-32-39_896021.csv" "$legacy/recording_2026-10-04_21-39-10_464419.csv" "$legacy/recording_2026-10-05_13-54-12_243718.csv" `
  --hardware-test-imu "$legacy/recording_2026-10-05_10-13-24_324997.csv" "$legacy/recording_2026-10-05_11-49-22_643662.csv" "$legacy/recording_2026-10-05_13-13-14_293288.csv" `
  --output outputs/validation/filter_comparison/hardware_test
```

## Common time axis and timing quality

Firmware anchors EMG to the ESP32 clock and advances by the nominal sample
period. Each BLE fragment carries a first timestamp that includes its offset
within the block. The parser advances from that tick by the sample period. The
IMU packet carries acquisition ticks for
each sensor. BLE maps both streams to host monotonic nanoseconds via the measured
offset and clock rate. Camera tracking carries the host RGB-frame receipt time
through depth pairing and tracking, using the OAK-D device clock to pair camera
frames and depth maps. The OAK-D device clock is never directly subtracted from
the ESP32 clock. Depth maps are used during acquisition and are not exported by
the current recorder. Its metadata leaves `depth_times_file` empty.

`reconstruct_timestamps.py` reads the shared `trial_started_host_monotonic_ns` in
trial and sensor metadata and rejects conflicts. It falls back to one common
earliest timestamp in legacy recordings. Trial-time plots subtract the shared
trial origin. The EMG/IMU overlap view instead subtracts a shared origin at the
beginning of the overlap for display. Data retain their nanosecond stamps. The first and last
recorded samples rarely fall at exactly 0 and 8 seconds. Recording boundaries and
independent sampling phases differ by milliseconds even with perfect clock
alignment. Batch reception, unavailable depth, dropped packets, lost pose and
missing data at either end can increase the difference. Motion can start later than
the recording interval. Seconds of unexplained offset need independent evidence
before applying any correction.

A standalone BLE capture in this repository has two backwards EMG steps (4.15
and 5.95 ms), while its ESP32 timestamp rises by 250 µs in both cases and each
sequence/sample pair is unique. The packet clock fit changes at both boundaries.
Preprocessing now rejects non-increasing EMG rows without modifying the running
clock or filter state. Camera pose and observation duplicates keep the first
record for each timestamp and diagnostics count the discarded rows. Plots break
across gaps. Existing offline adjustments in
`original_synced_host_monotonic_ns` remain in the EMG CSV and are retained as
`original_timestamp_ns` in the output states. Preprocessing applies no new time
offsets. Large offsets such as those previously measured for S29/S100 cannot be
attributed confidently to firmware drift, acquisition losses or buffering from
their timestamps alone.

Inspect `summary.json` for stream bounds, large gaps, repeated or backwards
timestamps, clock/reception differences and common coverage before internal gaps.
Fusion should choose the timeline and resample within valid contiguous intervals,
using age limits for camera observations. Keep faster sensor features at an
appropriate bandwidth before reducing their rate. An unavailable sample outside
coverage or across a long gap should reach fusion as unavailable. Where a sensor
can be omitted temporarily, fusion may use the remaining valid measurements.

## Run all tests and validation

Run the code tests from the project root. They use small fixtures and do not
need the trial recordings. The terminal prints each test name and the final total.

```powershell
python Software/Preprocessing/test_preprocessing.py -v
```

For data validation, first export the trials with `main.py` if processed CSVs
are unavailable. In the interactive menu, choose **5. Process all recordings**.
Then run the complete validation suite for the selected subject.

```powershell
python Software/Preprocessing/validate_preprocessing.py all --subject S100 --recordings outputs/recordings --processed outputs/processed --output outputs/validation
Get-Content outputs/validation/validation_run.json
```

`--recordings`, `--processed` and `--output` select alternative input and output
directories. The consolidated suite runs each report independently and writes
`validation_run.json`. An incomplete report leaves the other reports available
and gives the command a nonzero exit status.

| Report | Output under `outputs/validation/` |
|---|---|
| Trial and group overview | `validation_summary.csv`, `validation_by_group.csv` |
| EMG and IMU diagnostics | `emg/` and `imu/`, with CSVs and plots |
| Shoulder stabilization | `shoulder/`, with `shoulder_metrics.csv` and plots |
| Raw camera geometry | `geometry/`, with a plot per usable pose file |
| EMA comparisons | `filter_comparison/`, with `filter_metrics.csv` and six plots |

Individual commands are `overview`, `emg`, `imu`, `shoulder`, `geometry` and
`filters`. Use `--plot` with standalone `emg` and `imu` to save PNGs. Standalone
`geometry` accepts a single JSON or JSONL input, displays the plot by default
and accepts `--save` or `--output` for a file.

```powershell
python Software/Preprocessing/validate_preprocessing.py --help
python Software/Preprocessing/validate_preprocessing.py imu --subject S100 --plot --recordings outputs/recordings --processed outputs/processed --output outputs/validation/imu
python Software/Preprocessing/validate_preprocessing.py geometry path/to/pose.json --save
```
