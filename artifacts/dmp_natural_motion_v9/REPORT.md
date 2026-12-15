# Natural Motion V9

V9 is a genuine DMP rollout trained from 321 eligible processed demonstrations. It uses no IK replacement, hardcoded waypoint, endpoint correction, cup-success optimization, or invented calibration.

## Corrections

- One slope-constrained alignment and one canonical phase cover the complete movement; the DMP state is not reset at phase boundaries.
- Fit and rollout both use absolute forcing (`scale = 1`), eliminating the discontinuous near-zero/opposite-sign endpoint scaling.
- Forcing, start, and goal use the same equal-contribution pointwise mean of the aligned cohort.
- Basis count and ridge were selected only on the participant-separated validation group. The test group remained held out until selection was fixed.

## Independent test results

| Model | Joint RMSE (deg) | Cartesian RMSE (m) | Shape correlation | Jerk (rad/s^3) | Boundary acceleration jump (deg/s^2) | Rotation reversals | Learned duration (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| V7 | 20.908 | 0.194 | 0.214 | 24.004 | 493.904 | 4 | 7.338 |
| V8 | 16.976 | 0.166 | 0.242 | 36.773 | 649.466 | 2 | 7.338 |
| V9 | 15.712 | 0.127 | 0.717 | 3.284 | 30.593 | 2 | 7.718 |

Split: 245/41/35 recordings and 22/4/4 participants for train/validation/test. Selected parameters: 15 basis functions, ridge 0.01.

## PyBullet verification

Motion-only playback completed with zero clipping and zero joint-limit violations. Command/actual RMSE was 0.038 deg. Hardware-limit-preserving time scaling increased the 7.718 s learned duration to 34.357 s. In the unchanged cup scene, playback completed with zero joint-limit violations and 2.950 deg command/actual RMSE; it did not grasp or transfer the cup. This failure is retained as a scientific result.

## Limitations

The joints are camera-derived and camera-to-robot workspace registration is unavailable. Phase labels are wrist-speed proxies rather than measured contact. Absolute forcing is appropriate for faithful fixed-task reproduction but does not provide spatial goal generalization. The remaining 34.357 s safe execution time shows that deployment acceleration constraints are still active; no constraints were relaxed.
