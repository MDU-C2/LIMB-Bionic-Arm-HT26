# AURORA phase-specific cup-transfer DMP

This artifact corrects the nearly static/waving rollout in
`artifacts/dmp_multidem/model.npz` without modifying that baseline.

## Result

- 330 movement recordings inspected; 321 accepted and used in the final refit.
- Participant-separated evaluation: 245 train, 41 validation, 35 test recordings.
- Selected 15 Gaussian basis functions from 15, 30, 50, and 100.
- Full-trajectory baseline range was only 1.7–32.5 degrees across the four channels.
- Corrected phase-DMP range is 23.1–49.0 degrees and has zero robot-limit clipping.
- Test joint RMSE improved from 20.45 to 18.01 degrees.
- Test end-effector path RMSE was 0.172 m for the baseline and 0.182 m for the phase DMP.
- Mean phase endpoint errors (baseline -> corrected): reach 0.181 -> 0.176 m,
  pickup 0.203 -> 0.175 m, transport 0.193 -> 0.188 m, placement
  0.152 -> 0.173 m, retreat 0.108 -> 0.112 m.

The model uses wrist-speed dwell regions as kinematic proxies for pickup and
placement. The processed dataset has no verified cup-contact labels, so those
events must not be interpreted as measured grasp/release.

## Files

- `model.npz`: trained five-phase deployment model.
- `results.json`: diagnosis, split, validation, phase accuracy, and limitations.
- `config.json`: model contract and playback command.
- `trajectory_diagnosis.png`: raw, phase-aligned, baseline, and corrected joints.
- `end_effector_paths.png`: recorded and learned paths in the restored scene.
- `phase_reaching_accuracy.png`: phase endpoint comparison.
- `playback_diagnostics_dmp_only.*`: genuine phase-DMP simulation results.
- `playback_diagnostics_hybrid.*`: explicitly programmed hybrid comparison.
- `playback_diagnostics_hybrid_legacy.*`: preserved earlier hybrid result.

## Run

From the repository root:

```powershell
$env:PYTHONPATH='src'
python -m aurora.simulation.dmp.multidem_playback --model artifacts/dmp_cup_transfer/model.npz --method phase --auto-grasp --report artifacts/dmp_cup_transfer/playback_diagnostics.json
```

`--method phase` executes the raw learned forcing-term rollout at every saved
sample. It permits temporal scaling and motor feedback but performs no IK,
spatial retargeting, minimum-jerk replacement, or joint-limit clipping. For the
programmed comparison use `--method hybrid` and a separate report path.

The GUI's **Play trained multi-demonstration DMP** tool defaults to this model.
Playback restores the existing table, red cup, and green target, with speed,
reset, and pause controls. Speed 1.0 is the fastest trajectory satisfying the
configured motor velocity and acceleration limits. Optional simulated grasp
uses no EMG or hardware and requires physical contact plus valid proximity.

## Verified playback results

Saved phase timing is 7.696 s, versus 7.718 s median in the 321 accepted
processed demonstrations.

| Controller | Time | Closest target distance | Release | Retreat |
|---|---:|---:|---|---|
| Learned phase DMP, temporal scaling only | 149.902 s | 0.113 m | No | No |
| Programmed DMP/IK/minimum-jerk hybrid | 14.827 s | 0.024 m | Yes | Yes |

Both runs had zero joint-limit violations. The DMP-only failure is the valid
scientific result. The hybrid success must not be attributed to learned DMP
behavior. Automatic grasp/release is also programmed: it requires physical
proximity and contact, then creates/removes a PyBullet fixed constraint.

## Remaining limitation

The independent phase-DMP test used 245 training, 41 validation, and 35 test
recordings split by participant. The saved deployment model was subsequently
refitted on all 321 recordings and therefore has no remaining held-out test
set. The full-trajectory baseline loaded in this artifact was also the final
all-data deployment model, so its comparison here is descriptive rather than
independent. PyBullet contact impulses can exceed configured actuator
acceleration even while reference and motor commands remain limited.
