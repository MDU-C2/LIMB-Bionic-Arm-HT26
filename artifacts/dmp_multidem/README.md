# AURORA multi-demonstration DMP

This artifact was trained from the real processed dataset at `D:\processed.zip` without modifying the archive. Its SHA-256 is recorded in `results.json`.

## Dataset and split

- 330 movement recordings inspected across 30 participants.
- 321 recordings accepted; 9 rejected for missing `fused_state.csv` or fewer than 20 complete four-channel camera samples.
- Participant split: 245 train recordings (22 participants), 41 validation recordings (4 participants), and 35 test recordings (4 participants).
- The deployment model was refit with all 321 eligible recordings only after held-out evaluation.
- EMG and grip data are never loaded or used. Missing EMG is not an exclusion reason.

The four model channels, in order, are `elbow_flexion`, `shoulder_flexion`, `shoulder_abduction`, and `shoulder_rotation_proxy`. Processed camera joint estimates provide these channels. Both processed IMU streams must contain valid, time-overlapping orientation data, but their uncalibrated sensor frames are not re-fused into the joint estimates.

## Training and results

Trajectories are validated, resampled to 201 samples, and aligned with monotonic four-channel dynamic time warping to an observed medoid. No filtering, smoothing, calibration, or sensor fusion is repeated. DMP derivatives use numerical gradients. Training uses a shared canonical phase, Gaussian basis functions, and ridge regression (`lambda=1e-4`).

Validation joint RMSE selected 15 basis functions:

| Basis functions | RMSE (deg) |
| ---: | ---: |
| 15 | 16.594 |
| 30 | 16.640 |
| 50 | 16.662 |
| 100 | 16.668 |

Held-out test results:

| Method | Joint RMSE (deg) | Max error (deg) | End-effector RMSE (m) | Mean endpoint error (m) | Jerk RMS (rad/s³) | Robot-limit clipped values |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Direct playback | 14.236 | 115.557 | 0.1047 | 0.0000 | 214.230 | 10.73% |
| Single-demo DMP | 48.298 | 385.538 | 0.2928 | 0.1124 | 30.358 | 19.62% |
| Multi-demo DMP | 20.610 | 122.881 | 0.2393 | 0.0673 | 5.234 | 11.54% |

Direct playback is more accurate on this held-out split; the multi-demo DMP is substantially smoother and clearly improves over the single-demo DMP. These results are preserved rather than selecting or altering trajectories to make the multi-demo model appear superior.

## Files

- `model.npz`: trained weights for multi- and single-demo DMPs plus the direct-playback reference and deployment defaults.
- `config.json`: model/channel/training configuration.
- `dataset_manifest.csv`: every accepted/rejected recording, split, and reason.
- `results.json`: complete validation/test metrics, mapping, provenance, and limitations.
- `basis_validation.png`, `method_comparison.png`, `representative_trajectories.png`: comparison plots.

## Run from the AURORA GUI

1. Start AURORA in its configured environment.
2. Open **Simulation** and select **DMP tools**.
3. Choose **Play trained multi-demonstration DMP**.
4. Select `model.npz`, choose `direct`, `single`, or `multi`, set the initial speed, and start.
5. In PyBullet, use the speed slider, **Reset playback**, and **Play / pause**. The `R` and Space keys provide the same reset and pause controls.

Command-line playback:

```powershell
python -m aurora.simulation.dmp.multidem_playback --model artifacts/dmp_multidem/model.npz --method multi
```

Reproduce training and evaluation:

```powershell
python -m aurora.simulation.dmp.multidem --dataset "D:\processed.zip" --output artifacts/dmp_multidem
```

The simulator retargets the first human pose to the existing `LIVE_ALIGNMENT_POSE_DEG` and then applies the verified signs, 90-degree shoulder offset, and existing robot limits. The saved default multi-DMP playback completes headlessly with zero clipped values.

## Limitations

- Dataset metadata states that physical sensor alignment and timing accuracy were not validated.
- IMU sensor-to-arm frames are uncalibrated, so using them to synthesize joint angles would require unsupported new calibration/fusion.
- `shoulder_rotation_proxy` is a camera-derived proxy, not a directly measured actuator angle.
- Some held-out participant trajectories exceed the robot workspace after start-pose retargeting and are safely clipped; the percentage is reported above.
- End-effector and endpoint results are PyBullet kinematic reconstruction metrics, not physical hardware tracking measurements.
- This integration is simulation-only and contains no EMG, grip, finger, or hardware control.
