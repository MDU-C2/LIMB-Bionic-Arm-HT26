# Two-table lab layout

Open **Simulation** to change the cup table. **Reset lab** restores the four defaults. Restart the simulation after editing. The fields are shared with the V11 and camera pickup forms.

![Plan, side elevation and arm dimensions for the default lab](lab-layout.svg)

## Set up the lab

Stand in front of the white cup table facing the robot. The rear edge is the edge nearest the robot. Measure from the shoulder pivot projected onto the floor. All distances in this guide are in centimetres.

| Setting | Default (cm) | Accepted range (cm) | What moves |
| --- | ---: | ---: | --- |
| Width | 60 | 45 to 100 | Left edge, keeping the right edge fixed |
| Depth | 60 | 35 to 100 | Front edge, keeping the rear edge fixed |
| Height | 72 | 25 to 95 | Cup tabletop and both marks, relative to floor |
| Shoulder to rear edge | 28 | 14 to 60 | Entire cup table in front of the shoulder |

The shoulder is 17 cm in from the right edge. The bench projects 8 cm in front of the shoulder, inferred from the 28 cm setback and 20 cm clear gap in the sketch. For example, enter **33** for a **25 cm** clear gap. The cup table is 4 cm lower than the bench at the default height.

## Measurement record

| Reference | Distance (cm) | Basis |
| --- | ---: | --- |
| Floor to bench top | 76 | Handwritten measurement |
| Bench top to shoulder | 40 | Handwritten measurement |
| Floor to shoulder | 116 | 76 + 40 |
| Cup tabletop to shoulder | 44 | 116 minus 72 at default height |
| Torso width | 31 | Handwritten measurement, scaled LIMB1 shell |
| Shoulder to elbow | 36 | Explicit measurement list. The sketch appears to say 34. Confirm pivot to pivot on the rig. |
| Elbow to wrist | 30 | Both notes |
| Wrist to model grip point | 10.5 | Model offset. The hand retains its original mesh. |
| Cup height / diameter | 10 / about 7 | User measurement and estimate. Simulated mass is assumed to be 100 g. |
| Mark diameter / centre spacing | 8 / 30 | Nominal circles 2 and 3. Across the 60 cm top the spans are 11 + 8 + 22 + 8 + 11. |
| Mark row from rear edge | about 29 | Photo estimate at depth 60. The row stays 1 cm behind the table centre. |
| Short guides near positions 1 and 4 | about 8 long | Estimated centres 8 and 25 from the right edge, 6 from the rear |
| Bench width / depth / lateral clearance to shoulder | about 70 / 48 / 7 | Visual estimates. Base yaw is estimated at -28 degrees. |

The full arm outline in the sketch appears to be about 80 cm. The endpoints of that dimension, the outer width and the last offset in the notes are unclear. Remeasure the fingertip reach and shoulder mounting offsets before treating them as calibration data. The torso extends an estimated 3.5 cm beyond the side of the bench and is visual only. Both tables, the bench supports and the cup have collision shapes.

## Reproduce a layout

The static drawing above shows the default layout. Camera clicks and custom dimensions apply to the simulation only. To try a custom layout in the project environment, run the following command.

```powershell
python -m aurora.simulation.dmp.v11 --live --once --width 66 --depth 55 --height 71.5 --gap 32
```

The interactive launcher accepts the same values through `--table-width-cm`, `--table-depth-cm`, `--table-height-cm` and `--table-gap-cm`. Both gap options mean **shoulder to rear edge**. Mark 2 is on the right, mark 3 on the left. Camera mapping replaces their centres for that transfer.

[Shared settings](../src/aurora/simulation/dmp/table_settings.py) define the remaining model dimensions. After changing them, update the static drawing, check reach and rerun [local validation](validation.md). Accepted input ranges do not guarantee that the arm can reach the marks. Fixed keyboard demo poses and baseline trials use the nominal layout. The [comparison views](arm-twin.md) isolate the arm and torso for alignment. The physical arm uses its own homing, taught positions and limits.
