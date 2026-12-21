# Known limits and next experiments

| Current limitation | Useful next check | Evidence to keep |
| --- | --- | --- |
| The arm can lose steps while the reported counts appear correct. | Compare physical marks against the estimate after repeated unloaded returns. If encoders become available, log them alongside step counts before considering closed-loop control. | Per-axis independent angles, direction, load, drift and restart behaviour. |
| Simulation sees exact cup coordinates in the recentered trials. The physical camera gate checks a fixed pickup area. | Compare estimated cup centres with independently measured points over the table, including missed detections. Repeat after moving the camera. | Signed X/Y error in mm, detection rate and calibration setup. |
| The virtual cup uses assumed mass, friction and grip settings. Table height and placement affect contact. | Measure the scene, rerun [paired perturbations](validation.md) and vary one condition at a time before combining them. | Settings, all failures, collisions, release and placement errors. |
| V11 and the standard twin use different joint ranges. The nine-stage plan omits parts of V11. | Review [per-axis conflicts](mug-pickup.md#motor-limits) against measured calibration. Keep the taught plan separate. | First conflict by phase, measured limits and unloaded bench observations. |
| Synthetic filter error and training counts cannot establish accuracy on new participants. | Use an independent synchronized angle reference and participant-separated evaluation for learned models. | Sensor quality, reference uncertainty, split IDs and errors per participant. |
| Final mechanical revisions are unconfirmed. | Match the assembled arm to the [CAD inventory](../hardware/cad/README.md) before changing geometry. | Revisioned assembly, parts, units and deviations from the model. |

## Handover after a lab session

Record which checks were completed, what changed since the previous session and what remains blocked. Keep raw inputs and results in approved storage. Give the next team the run IDs and reproducible settings without sharing credentials or identifiable recordings.
