# IMU-Vision Sensor Fusion (Offline)

This module combines camera and IMU measurements from previously recorded, preprocessed arm movements. The current workflow is offline: it processes saved trials and does not start a live recording. EMG is not used by this data-fusion workflow.

## Project origin

This module is based on the data-fusion code from LIMB-HT25. The original README credits Oscar Ågren for the implementation. I adapted the execution workflow for my project so it processes existing preprocessed recordings offline. The complementary and EKF filter implementations were kept unchanged.

## Fusion algorithms

The offline replay runs both existing filters for each trial:

- **Complementary filter:** predicts motion from IMU measurements and corrects the estimate with camera position observations.
- **Extended Kalman filter (EKF):** predicts the state from IMU measurements, applies camera position observations, and maintains state covariance.

The filters estimate position, velocity, and orientation. The replay uses the saved timestamps to process the IMU samples up to each camera observation.

## Changes in this version

- `fusion_main.py` uses an offline batch workflow for a processed trial folder or processed-data root folder.
- It reads `camera_processed.csv` and the available `imu_sensor_0_processed.csv` and `imu_sensor_1_processed.csv` files.
- It runs both the complementary filter and EKF; it does not perform new acquisition or EMG processing.
- Unit conversions are handled at the replay boundary: acceleration from g to m/s², gyroscope from degrees/s to radians/s, and camera position from metres to millimetres.
- Each processed trial receives `fused_state.csv` and `fusion_summary.json`.
- The original `complementary_filter.py` and `ekf_filter.py` implementations were not changed for this offline execution workflow.

## Input data

Each trial should be in the Preprocessing output and contain `camera_processed.csv`. Processed IMU files are used when present. A processed root can contain multiple participant and trial folders; the offline workflow searches it for trials with camera data.

The current sensor mapping is sensor 0 = forearm/wrist and sensor 1 = upper arm/elbow. The camera positions are read from the preprocessed arm observations.

## Output files

- **`fused_state.csv`** — one row per camera observation, containing timestamps, camera arm positions and angles, validity, and complementary-filter and EKF state estimates.
- **`fusion_summary.json`** — observation counts, sensor mapping, unit conversions, and a coordinate-alignment warning.

Position is reported in millimetres, velocity in millimetres per second, orientation as a quaternion (`w`, `x`, `y`, `z`), and camera joint angles in degrees.

## Limitations

The summary warns that IMU-to-arm/camera coordinate alignment is not calibrated or validated. Although both filters run, the fused position estimates are exploratory and should not be treated as validated movement trajectories or robot commands.

For camera-only DMP training, use the camera-derived joint angles from `camera_processed.csv` and leave `fused_state.csv` out of the DMP input.

## Files

- `fusion_main.py` — offline replay and output generation.
- `complementary_filter.py` — complementary-filter implementation.
- `ekf_filter.py` — EKF implementation.
- `EKF_GUIDE.md` — EKF background and state-model documentation.