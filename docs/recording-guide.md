# Recording formats and quality

Use the [workflow guide](workflow-guide.md) for the operator sequence, visual
preparation steps, trial timing, processing and export. This page describes the
saved data and numerical reference fit.

## Electrode placement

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

## Before the first trial

Attach both IMUs securely, connect camera + BLE under **Record**, then choose
**Calibrate subject**. Start each step with **Start step** when the subject is ready.
During **STILL**, hold the upper arm beside the body, elbow about 90 degrees and
thumb up for five seconds. IMU zeroing starts in this step. Complete the guided
raise, bend, turn and return movements, followed by EMG relax, grip and release.
Finish all reference steps before starting raw trials. Fit and EMG amplitude
checks are saved for review; they do not block raw recording. No table-zero
step is needed. Mount the sensors before the still reference.

Zeroing establishes a reference and estimates gyro bias; it does not make a bent
human elbow anatomically zero degrees or remove gravity from raw acceleration.
The movement steps also fit the sensor mounting directions. The saved raw IMU
samples remain unchanged.

Reuse the reference across natural, slow and fast trials while the same
subject, arm, sensor mounting, camera position and BLE connection remain unchanged.
Return the hand to marker 1 and the cup to marker 2 before each trial. Repeat the
full calibration after changing the subject or arm, moving a sensor or camera,
or reconnecting BLE. Do not re-zero during a trial.

## Reference fitting

The fit uses isolated gyro axes plus the still gravity direction to construct
proper three-dimensional sensor-to-segment rotations. A stereo reference checks
the starting pose and movement directions. The upper-arm frame assumes the
upper arm hangs beside an upright body during the still reference. The method
is a constrained project implementation, not the three-IMU/magnetometer method
in the literature. Its checks do not establish anatomical accuracy.

Checks cover sample continuity, stillness, movement range, dominant-axis quality,
axis consistency, stereo observations and the return pose. Failed checks name
the movement to repeat. These thresholds are initial collection settings to
evaluate in the pilot; they are not published clinical acceptance thresholds.

References go in `SUBJECT/references/R001_DATE_TIME/`. They contain raw signals,
camera observations, actual cue timestamps and `alignment.json`. This file keeps passed
or failed status, mounting matrices, gyro biases, checks, settings, source hashes
and code hashes. `reference_checks` also keeps IMU zero and EMG results. References which
fail remain available for inspection. A finished sequence enables raw trials
even when these checks fail or reference packets were lost. A cancelled sequence,
failed file save or BLE reconnect requires a new reference sequence.

Trials link the subject reference and copy its checks. They carry an alignment
profile only when its fit passed and the connection remains valid.
`sensor_to_arm_alignment: fitted` means a numerical fit passed these collection
checks. `accuracy_validated: false` records the remaining need for physical
validation. A new subject, moved sensor or BLE reconnect needs a new calibration.
Moving the camera also requires a new reference. The fit does not independently
track the trunk or resolve six-axis heading drift during later motion.

For diagnostics only, the command-line recorder accepts `--raw-only`, optionally
with `--no-depth`. This explicitly skips the reference sequence; it is not the
normal participant collection workflow. It still saves all available raw data
and its calibration status. Existing raw-only recordings remain readable.

## Saved files

```text
outputs/recordings/S01/T001_DATE_TIME/
    trial.json
    ble/
        emg.csv
        imu.csv
        imu_aligned.csv         # derived segment-frame copy after passed alignment
        packets.jsonl
        meta.json
    camera/
        frame_times.jsonl
        pose.json
        meta.json
```

`trial.json` keeps subject, arm, trial ID, requested pace, timing settings,
reference link, alignment profile, calibration, stream health and completion status. Sources start
sequentially at the software GO transition and keep their actual timestamps;
opening their files does not establish simultaneous acquisition.
If a stream stops, available streams keep recording. Detected interruptions mark
the attempt incomplete. File-write errors stop the attempt. `complete` describes
capture completion, not task success. New trials keep `movement_labels: not_reviewed`,
`task_completion_verified: false` and `quality_review_required: true`.

Guided cup trials use `protocol_version: 3`. Calibrated captures use
`recording_mode: raw_with_alignment` when alignment is available, otherwise
`raw_signals`. Both preserve the received samples. Failed alignment never creates
an aligned IMU file. Raw capture needs camera, both IMUs and EMG receipt, plus
depth receipt when enabled. Arm, hand, cup and grip detection are not start gates.
`movement_go_host_monotonic_ns` marks the software GO cue.
`recording_ended_host_monotonic_ns` marks capture end.
`movement_duration_seconds` is time recorded after GO, not measured movement time.
`cue_events` saves recorder cues with `delivery: operator`; countdown cues have
negative `time_s` because they precede trial-file creation. The times do not
measure audio onset or the subject's response. `operator_events` is empty in the
normal flow. Older trials may contain manual markers; those remain readable.
`protocol.repeat_of` links repeated attempts. A cancelled countdown has no files;
started, interrupted or repeated attempts stay on disk. Older recordings are unchanged.

Raw BLE files contain received EMG ADC samples, both IMUs' acceleration and
angular velocity, and the original packet bytes. `imu_aligned.csv` rotates acceleration and
bias-corrected gyro into segment coordinates: X positive flexion, Y towards the
hand, Z = X cross Y. It uses g and degrees/s, preserves packet/timestamp fields,
and does not contain joint angles. The raw file remains unchanged.
Nominal high-rate firmware sends
EMG at 4,000 samples/s and each IMU at about 100 samples/s. Review actual periods,
missing samples, sequence gaps and decode errors in the recording metadata.
`quality_flags` lists calibration, packet, camera and signal warnings separately
from capture completion. EMG `packet_health` includes `sample_count` and
`adc_rail_samples` (ADC <= 2 or >= 4093). Rail samples require review; they do
not identify a disconnected wire or prove muscle activation. Clipping warnings
do not discard raw samples or create grip labels. EMG training still excludes
invalid windows through its own processing and reviewed labels.

Cup recordings save camera observations in `pose.json` and source-frame
timestamps in `frame_times.jsonl`. Stereo depth still contributes to the saved
pose estimates during capture. The default does not write RGB video or raw
depth maps. Use `--save-camera-media` with the cup recorder CLI when the trial
requires RGB video and lossless depth maps.

Older recordings may include `video.mp4`, `depth/` and `depth_times.jsonl`.
Use the recorded timestamps for analysis. Fixed-rate video can repeat frames to
approximate playback time. Raw RGB is unmirrored and the operator view is mirrored.

`pose.json` contains tracking observations, all detected pose landmarks in
MediaPipe index order, available hand landmarks, cup boxes/scores and estimated
angles. Monocular world landmarks are model estimates, not measured depth.
Elbow flexion needs shoulder, elbow and wrist. Full trunk-relative shoulder
angles need visible trunk reference points; hidden hips leave those estimates
unavailable. `data` contains available depth-backed points with RGB x/y pixels
and `depth_m` in metres; `keypoints_camera_m` uses calibrated camera coordinates.
Hand landmark z in observations is relative model output, not stereo depth.

New camera files use `format_version: 3`. `source_frame_count` counts received
RGB frames written to video, `video_frame_count` counts encoded copies,
`observation_frame_count` counts tracking observations, `pose_frame_count` counts
depth-backed pose entries, and `depth_frame_count` counts saved maps. Trial counts
use the `camera_` prefix. Tracking can skip frames and can be rerun from video.
`capture_health` records bounded-queue overruns, camera sequence gaps and errors.
Older camera recordings may contain mirrored, annotated video; inspect
`video_kind`, `video_mirrored` and coordinate notes before processing.

For BLE/camera alignment use BLE `synced_host_monotonic_ns` and camera
`host_monotonic_ns`. Camera host times mark frame receipt before tracking in
all recorders; `timestamp_reference` records that meaning. BLE clock-sync metadata
includes estimated uncertainty. These are host-aligned times, not proof of
simultaneous sensor sampling. After a BLE reconnect, `packets.jsonl` records
`connection_generation` and metadata keeps `time_sync_epochs`. Synced sample
times stay empty until the new clock fit is available. Review epochs separately.

## Raw diagnostics and derived data

**Tools → Raw capture** keeps individual BLE, camera and USB entry points
available. Sources save separate folders with shared subject/session metadata.
Guided grip captures add `emg_trial.json` cues and `emg_trial_features.csv`.
Cues and older operator marker observations need review against actual movement.

[Signal inspection](signal-inspection.md) describes plotting, sample-gap rejection
and EMG filtering. [EMG learning](emg-learning.md) describes reviewed labels and
participant evaluation. Processing creates derived files and preserves raw input.
