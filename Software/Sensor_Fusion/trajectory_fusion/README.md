# Trajectory fusion

Trajectory fusion estimates the shoulder, elbow, and wrist in the OAK-D camera frame. It reads recorded sensor events, fits the relationship between the two IMUs and the arm segments, and runs an offline event-by-event replay. All exported positions use metres.

## Input and calibration

The estimator reads `outputs/processed/<subject>/<trial>/fusion_events.jsonl`. The input contains stereo-derived camera joint points and preprocessed orientation quaternions for IMU 1 on the upper arm and IMU 0 near the wrist. The quaternion estimates already combine the gyroscope and accelerometer in preprocessing.

[calibration.py](calibration.py) estimates each segment's direction in the local IMU frame and an alignment to the camera frame. It also estimates fixed segment lengths from the median camera measurements in the calibration trials. The upper arm can use a separate set of movements with more upper-arm rotation.

For S100 trials recorded on 26 November 2026, the menu uses T013, T014, T016, and T017 for forearm direction and segment lengths, and the four-point movements T010–T012 for upper-arm direction. It excludes the selected trial from these calibration sets. For other recordings, it looks for up to three nearby usable trials with the same mounting-session ID recorded in `outputs/recordings/<subject>/<trial>/trial.json`. If it finds none, the menu uses the selected trial to calibrate the visual preview. Use separate calibration and evaluation trials when measuring accuracy.

## How the EKF works

1. **Initialize the arm.** At the first accepted camera frame, place the shoulder at the preprocessed camera point and initialize the upper-arm and forearm directions from the three observed joints.
2. **Predict at IMU events.** Apply the change in calibrated segment direction to the corresponding estimated direction. In the menu, the EKF uses half the change in segment-axis direction and omits rotation about that axis. Both segments keep their calibrated lengths. The shoulder holds its latest accepted camera position.
3. **Correct at camera events.** Anchor the shoulder at the accepted camera point and compare the estimated elbow and wrist with the camera measurements. The EKF linearizes the joint-position model, then uses its covariance and observation noise to update the two segment directions. Camera points based on a bounded or substituted shoulder are skipped.
4. **Report tracking validity.** Predictions require recent orientation data from both IMUs within 50 ms and a camera anchor within 500 ms. When the estimate expires it is marked unavailable until a valid camera frame initializes it again.

[arm_ekf.py](arm_ekf.py) implements the prediction and measurement update. [event_replay.py](event_replay.py) handles timestamps, tracking validity, and CSV export. Use its `--help` for noise settings and the weighted replay baseline. The EKF also supports a free-shoulder mode for comparison. The menu uses the anchored mode.

## Run and inspect

Use the environment in the [package overview](../README.md). From the repository root, run `python Software/Sensor_Fusion/main.py`, select **5. Trajectory: Preview**, and choose a subject and trial. The menu saves a timestamped CSV and eight-second GIF in `outputs/trajectory_fusion_preview/` and opens the GIF. Blue shows the latest accepted camera pose and green shows the EKF estimate. Camera X is lateral, Y points up, and Z is signed depth.

For a reproducible run with explicit calibration trials:

```powershell
python -m Software.Sensor_Fusion.trajectory_fusion.event_replay S100 T011 --fit T013 T014 T016 T017 --upper-arm-fit T010 T012 --ekf --ekf-swing-gain 0.5 --output outputs/trajectory_fusion_preview/S100-T011.csv
python -m Software.Sensor_Fusion.trajectory_fusion.animate_replay outputs/trajectory_fusion_preview/S100-T011.csv --output outputs/trajectory_fusion_preview/S100-T011.gif
```

The CSV preserves trial-relative time, original timestamp, sensor source, update type, and validity. Accepted camera rows include the observed joints. Valid estimate rows include the fused joints, including estimates between camera frames. Invalid estimates have blank coordinates. `--processed-root` overrides the preprocessed input path.

## Export trajectories

Choose **6. Trajectory: Export** in the sensor fusion menu and select a
subject and trial. The export uses the same automatic calibration and EKF as
the preview. Each run creates a dated directory under
`outputs/Trajectory_estimation/<subject>/<trial>/` containing:

| File | Contents |
| --- | --- |
| `trajectory_events.csv` | Estimates at original event timestamps, camera observations, and validity flags. |
| `trajectory_uniform.csv` | Fused 3D joint positions in metres, sampled uniformly at approximately 30 Hz within each valid segment. Original segment start and end times are preserved. Invalid spans split the trajectory. |
| `summary.json` | Calibration trials, filter settings, coverage, and the exact sample interval and bounds for each segment. |

These are trajectory estimates in camera coordinates. A downstream DMP adapter
can choose the required robot coordinate frame, joint representation, and
training format.

To export several trials, pass their IDs to the export module:

```powershell
python -m Software.Sensor_Fusion.trajectory_fusion.export S100 T010 T011 T012 --reference-status documented
```

## Further development

- Validate alignment across mounting sessions using dedicated calibration movements and separate test trials.
- Tune observation and process noise on several movement types, comparing motion continuity, held-out camera error, and waypoint accuracy where reference points are available.
- Investigate whether camera observation quality should change the EKF's measurement noise frame by frame and assess recovery through longer gaps.
