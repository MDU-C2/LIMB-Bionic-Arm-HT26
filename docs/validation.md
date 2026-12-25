# Local validation

Run these commands from the **source checkout** using the Python installed by [Setup](../scripts/README.md). No sensors, network or motor connection are required after setup. For the Windows managed environment, open PowerShell in the project folder and select the saved Python for this session.

```powershell
$prefix = (Get-Content .aurora/runtime.json -Raw | ConvertFrom-Json).prefix
$env:PATH = "$prefix\Library\bin;$prefix;$env:PATH"
python -c "import sys; print(sys.executable)"
```

Check the printed path against the saved prefix. On macOS/Linux use `.aurora/env/bin/python` in place of `python` below.

| Question | Command | Evidence |
| --- | --- | --- |
| Can the default transfer run here? | `python scripts/check_offline.py` | Nominal simulation and synthetic sensor comparison |
| What changes when the setup varies? | `python scripts/check_offline.py --full --workers 3` | Same comparison and 101 V11 simulations including nominal |
| Does the software pass its checks? | `python scripts/check_project.py --suite all` | Local module results, skips and failures. See [test scope](../tests/README.md). |
| Can an installed copy find its resources? | `python scripts/check_package.py` | Temporary install, model loading and offline playback |

Each `check_offline.py` run creates a new `outputs/validation/<UTC timestamp>/`. Keep `settings.json` with its results. If `local_changes` is true, preserve the relevant changes too. A missing Git revision means the version could not be determined. A nonzero exit indicates an execution problem or failed nominal case. Stress cases can fail in a completed sweep. An interrupted sweep may leave `trials.pending.csv`. Use only a completed `trials.csv` with its matching `robustness.json`.

Check `table_cm` (width, depth, height and gap in cm) and `lab_geometry` in `settings.json` and the matching `nominal.json` or `robustness.json` against the [layout](lab-layout.md) before comparing runs. The height change for a trial is `table_height_offset_cm` in new nominal results. In `trials.csv` and older nominal results, a scalar `table_cm` means that same height change. Keep earlier 34 cm simulations separate from the 36 cm model. Rerun a complete sweep before quoting success rates for the current model.

## Read the results

**Nominal.** Inspect `nominal.json` or the `nominal` row of the full CSV. V11 evaluates at 240 Hz. It requires zero bench, preparation-table and arm-table contacts, no cup-table contact during carry, lift above 4 cm, opposing contact for more than 98% of the move, release, final XY error below 2 cm, final tilt below 5°, home error below 2 mm and joint bounds throughout. The exact gates live in `summarize` in `src/aurora/simulation/dmp/v11.py`. Check each failure before comparing errors. A dropped cup can travel far beyond the table.

**Paired stress cases.** The 45 standard cases include one nominal, 12 cup offsets, 3 masses, 2 diameters, 3 friction settings, 2 table heights, 10 single-joint biases and 12 repeats with exact pickup XY. Another 28 random settings each run twice with seed 11. Compare the same cases across columns in the JSON summary. Each value is `[passed, total]`.

| Conditions | Fixed initial mark | Exact initial XY |
| --- | --- | --- |
| Position only, ±1, ±2 or ±3 cm on either axis | `offset` | `observed` |
| Position, diameter, mass, friction, table height and joint bias together | `mixed` | `observed_mixed` |

Only the exact XY group receives the altered cup centre at the start. Both groups can use tactile feedback after contact. The controller estimates XY from a hand contact point, its surface normal and the nominal radius. A retry stays within the same trial. The simulations use ideal joint readback, a vertical range probe, cup tilt, lift and contact signals. Camera noise, encoder noise and installation errors beyond the recorded perturbations are outside this comparison.

The CSV records the number of retries, the trigger, any stop reason, estimated joint offsets in degrees and whether carry began. If carry never starts, the lift and opposition fields are zero and the trial fails. These zeros denote missing carry observations. Exclude stopped trials from return-accuracy summaries because the final wrist position is then a stopped pose. Count all trials in the success rate. Compare placement precision on matched successful trials and report the retry count separately.

The controller can compensate a constant command offset measured away from the joint stops. This test does not model a lost step after calibration or validate encoder hardware. The combined pass fraction depends on the selected challenges. Repeating the same seed checks reproducibility and adds no independent trials. Keep the older `artifacts/dmp_natural_motion_v11/` examples separate from the current lab layout.

**Sensor comparison.** See `fusion/comparison.json`, `estimates.csv` and `comparison.png`. A generated planar angle provides ground truth for 12 seconds at 100 Hz with a camera gap between 4 and 5 seconds. Compare RMSE, MAE and 95th-percentile absolute error on the same samples. See [fusion comparison](fusion-comparison.md) for measured data requirements.

## Physical trial record

Use a separate local record for the [supervised bench checks](bench-checklist.md). Define success criteria before collecting attempts. Use one row per attempt, include failures and mark unavailable measurements as missing. Keep measurements separate from commanded angles and simulator output.

```csv
run_id,utc,revision,firmware_profile,reference_id,plan_id,layout_id,start_x_mm,start_y_mm,target_x_mm,target_y_mm,final_x_mm,final_y_mm,grasp,lift,stable_release,table_contact,stop_reason,duration_s,reference_method,notes
```

For each layout describe the coordinate origin, axes, measured table and cup dimensions, instrument resolution and recording method. Count completed transfers over all attempted runs. Report placement errors for stable releases with the denominator and separately count drops, contacts and stops. A manually aligned video can illustrate a trajectory. Encoder-free step counts and PWM cannot establish tracking accuracy or grasp force.
