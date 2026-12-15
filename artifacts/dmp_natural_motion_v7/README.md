# Genuine camera-derived phase DMP (v7)

This model was trained from all 321 eligible processed demonstrations after a
participant-independent evaluation (245 train, 41 validation, 35 test). The
four joint trajectories are camera-derived. Camera-to-robot workspace
registration and IMU sensor-to-segment calibration remain unavailable.

No cup/target coordinates, IK, hardcoded waypoints, spatial endpoint
correction, trajectory clipping, EMG, or grip signal was used. Pickup and
placement are wrist-speed dwell proxies, not measured contact events.

## Changes from the preserved baseline

- robust training-derived dwell search intervals;
- slope-constrained phase DTW (maximum local dilation 2:1);
- Savitzky-Golay derivative estimation inside DMP regression;
- validation of one versus two displacement-pattern families (two families
  were rejected because the smaller family lacked enough recordings and
  participants);
- continuous position and velocity state across phase DMPs;
- four internal integration substeps per saved sample;
- deployment endpoints taken from the closest observed family-medoid candidate
  whose unmodified DMP rollout respects the existing joint limits.

## Independent test results

- Joint RMSE: 11.60 degrees (35 held-out recordings).
- Mean residual-shape correlation: 0.546.
- Median movement-range retention by channel: 0.75, 0.84, 1.14, 0.81.
- Jerk RMS: 59.70 rad/s^3; aligned recorded reference: 469.31 rad/s^3.
- Nominal DMP duration: 7.37 s; held-out recorded median: 7.70 s.
- Selected model: 100 basis functions, one supported movement family.

The recorded camera trajectories contain large derivative peaks. The learned
95th-percentile peaks remain 350-389 deg/s and 9,332-10,515 deg/s^2 across the
four channels. These values must not be interpreted as calibrated physical
joint dynamics.

## PyBullet verification

Genuine DMP-only playback completed with zero clipped values and zero joint
limit violations. Constraint-safe execution took 90.20 s, versus 149.92 s for
the previously preserved phase model. This is an improvement but is still not
human-like execution speed. No grasp was requested; cup-transfer success was
not an optimization or selection criterion.

Run from the repository root:

```powershell
$env:PYTHONPATH='src'
python -m aurora.simulation.dmp.multidem_playback --model artifacts/dmp_natural_motion_v7/model.npz --method phase
```

See `results.json` for held-out metrics and `playback_diagnostics.json` for the
actual simulation trace. Earlier models and exploratory v1-v6 artifacts are
preserved separately.
