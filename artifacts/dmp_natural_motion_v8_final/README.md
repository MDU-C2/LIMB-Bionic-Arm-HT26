# Natural Motion V8

V8 is a genuine five-phase DMP trained from all 321 eligible processed
demonstrations in `D:\processed.zip`. The participant-independent split is
unchanged from V7 (245 train, 41 validation, 35 test recordings).

Changes from V7:

- 30 Gaussian basis functions and ridge 100, selected using validation motion
  quality only. No cup-transfer outcome was used.
- Eight DMP integration substeps for numerical stability.
- Local constraint-safe temporal scaling. Every learned DMP position knot is
  preserved; no IK, waypoint, endpoint, or spatial trajectory correction is used.
- Dedicated motion-only playback removes the cup and target and disables grasp
  and release.

Independent test comparison:

| Metric | V7 | V8 |
|---|---:|---:|
| Joint RMSE | 11.596 deg | 11.034 deg |
| Shape correlation | 0.546 | 0.571 |
| Jerk RMS | 59.703 rad/s^3 | 26.641 rad/s^3 |
| Nominal DMP duration | 7.366 s | 7.366 s |
| Constraint-safe PyBullet duration | 66.462 s | 49.817 s |
| Command/actual RMSE | 3.079 deg | 1.620 deg |
| End-effector vertical reversals (DMP) | 13 | 5 |
| End-effector vertical reversals (PyBullet) | 51 | 7 |

V8 completed headless playback with zero clipped values and zero joint-position
limit violations. The duration remains longer than the recorded median (7.703 s)
because the existing robot speed and acceleration limits were not relaxed.
Camera-to-robot workspace registration remains unavailable; all four joint
trajectories remain camera-derived and shoulder rotation remains a proxy.

Run motion-only playback from the repository root:

```powershell
$env:PYTHONPATH="src"
python -m aurora.simulation.dmp.multidem_playback --model artifacts\dmp_natural_motion_v8_final\model.npz --method phase --motion-only
```

Detailed results are in `results.json`, `motion_only_diagnostics.json`, and
`comparison/v7_v8_comparison.json`.
