# Simulation controls and conventions

Use the [workflow guide](workflow-guide.md#control) for setup, calibration,
preview/physics selection and recorded replay.

## Keyboard

| Action | Keys |
| --- | --- |
| Shoulder up/down | W / S |
| Shoulder swing | A inward, D outward (relative to the torso) |
| Upper-arm rotation | Q / E |
| Elbow bend/extend | Up / Down |
| Wrist rotation | Left / Right |
| Close/open fingers | F / G |
| Reach, grab, or release | Space |
| Move toward the target | H |
| Change camera | C or Tab to cycle, 1 / 2 / 3 to select |
| Toggle target guide | T |
| Precise movement | Hold Ctrl |
| Show camera panels | P |
| Show sensor display | I |
| Advance live setup | K or L (live mode) |
| Reset the sim arm and cup | R |
| Quit | Escape |

Keyboard mode starts and resets with the arm fully down beside the table.
In live mode, **R** pauses and returns to the selected simulation zero while
retaining valid same-connection calibration. K/L advance the current live
preparation step. **Sensors moved / repeat preparation** invalidates calibration.

In the Live Sensor Monitor choose **Tabletop** or **Arm down** next to
**Sim arm at zero**. Hold the human arm in the pose you want to use as the
reference, click **Set live zero**, and hold still while the guide aligns it.
Press **Start control** when ready. The simulator follows changes from that
human pose around the selected sim pose. A human hand resting on the table
can therefore correspond to the sim arm down. Saved recordings and replay
retain their original reference.

## Scene and physics

Keyboard, sensor, recording replay and V11 cup transfer use the same
[two-table lab layout](lab-layout.md). Face the robot. The cup starts on
mark **2** on the right and moves to **3** on the left. The torso sits
on the rear bench. Change the cup table in **Simulation** before launch.

Keyboard reset starts at 28 degrees of shoulder swing. **D** swings outward
and increases the displayed angle past 40 degrees. **A** swings inward.
The five arm joints have no angular stops in manual keyboard control, in
both direct preview and motor physics. These poses can exceed physical
travel. Finger opening and closing stay bounded. The arm keys work in
either window and keep the same direction when the camera turns.
Releasing a key stops the command. Simulated motors may still be catching up.

Hold **H** to line up beside the cup, then hold **F** to grip. Press
**Space** to approach and grip automatically. **Space** or **G** cancels
the approach or releases a held cup. The reach estimate only checks
the target position. A side grip also needs space to turn the wrist and
contact at the thumb and an opposing finger. From below
the tabletop the arm turns outward, bends, then lifts past the edge.
Keyboard commands check both the arm and the held cup against the bench,
its supports and the cup table.
If a move is blocked, reverse direction or press **R** to reset. Custom
table positions can obstruct the assisted path. If the
starting pose has less than 3 mm clearance, keyboard mode stops at launch.
Increase **Shoulder to rear edge** or select **Reset lab** and relaunch.
In physics mode, open the fingers and withdraw the hand after placement.

The human arm selection does not change the robot model: control targets the
left robot arm. Direct preview applies the requested pose immediately. Motor physics uses
fixed timesteps, gravity, collision and actuator speed/force limits. See
[joint limits](joint-limits.md), [motor settings](motor-settings.md) and
[dynamics](simulation-dynamics.md). Table dimensions default to 60 x 60 cm;
other simulation dimensions do not change the participant collection protocol.

## Check live tracking

1. Strap the IMUs in place, keep both shoulders, elbow and wrist in view, and
   check the sensor streams. In **Simulation** leave **Motor physics** off for
   the first pass, then press **Run guided tracking check**. The check uses stereo.
2. Complete live preparation and start control in the sensor window. In the
   **Live tracking check** window, press **Start check**. Follow the still,
   elbow, shoulder, and forearm exercises, then the five open–grip–release cycles.
   Hold the starting pose briefly and return to it before the next exercise.
3. If you have an independent reading, such as a goniometer, enter its signed
   angle and press **Mark held angle** while holding that pose. Use the same
   angle convention as the displayed human channel. The check can run without
   marks, but only marked holds have a human angle error.
4. Save the report. **Open tracking reports** opens the local folder under
   the selected recording output. `tracking.csv` contains the human estimates,
   bounded robot targets, motor commands, simulated joint readings, and grip
   commands. `summary.json` includes still-pose variation, independent angle
   errors, target-at-limit counts and tracking coverage. Closing during a check
   saves a partial report.
5. If the preview follows well, repeat with **Motor physics** on. Compare the
   target-to-simulation errors and time series across equivalent exercises. A
   large error with a good human estimate can come from the joint limits, motor
   speed or simulated physics. Grip ranges describe what the controller asked
   for. Watch the hand to verify that it opens and releases in the scene.

The check measures the live fusion pipeline. DMP playback runs separately.

## Saved movement playback

**Tools / DMP / manual joints** provides fitting/export, saved/refitted
DMP playback, compatible camera pose playback and robot sliders. Saved DMP
rollouts keep their samples and timestep. An angles-only inherited fit assumes
one second. Endpoint changes below 0.02 radians retain the demonstration's
absolute amplitude, including returns to the start. Exports keep unclipped
radians; playback maps them into robot limits.

DMP durations and timesteps are in seconds. Fitting and rollout use the same
time scaling, including the velocity term, so changing duration preserves the
motion at the same phase. This follows the first-order equations in
[Ijspeert et al. (2013), equation 2.1](https://viterbik12.usc.edu/wp-content/uploads/2017/06/Dynamical-Movement-Primitives_-Learning-Attractor-Models-for-Motor-Behaviors.pdf).
Motor speed limits can lengthen actual playback beyond the requested duration.

**Tools / Movement profiles** retains camera profile playback,
comparison and optional recognition. Training results need independent evaluation.
See [live fusion](live-control.md) for sensor timing and observability limits.

## DMP experiments before participant data

Open **Tools → DMP / manual joints**. Use this sequence:

1. **Learn and compare DMP** starts with the bundled example folder. Leave start
   and end at zero to use the full example. Choose a new output folder and Run.
2. **Open DMP comparison** proposes the last experiment folder. Blue is the
   original; orange is the fitted DMP. Each joint also shows reconstruction error
   and RMSE in degrees, aligned by movement phase. Select duration 0.5, 1 or 2 to
   inspect faster or slower motion. This changes the view, not the saved files.
3. **Play DMP trajectory** proposes the experiment folder. Its duration multiplier
   applies to the exported trajectory: 0.5 takes half as long, 2 takes twice as long.
   Actual playback can take longer because of motor speed limits.
4. **Create synthetic cup trial for DMP** creates a four-second exercise with
   generated IMU/EMG packets and camera angle observations. It contains no video or
   participant measurements and is explicitly marked synthetic. Choose its
   `trial.json` in **Learn and compare DMP** to practise the future import flow.

A new experiment saves `experiment.json` (provenance, timing, settings and metrics),
`comparison.png`, `comparison.csv`, `comparison.npz` (source estimates and DMP),
`model.npz` (weights, basis functions, endpoints, channel names and units), and
compatible playback files. `angles.npz` contains unclipped actuator angles.
`dmp_rollout_clean.npz` also contains normalized EMG activation and grip targets
when the source is a cup trial. `timing.json` preserves the original duration
when refitting. Original source
files remain unchanged. The bundled legacy angles have no measured duration and
use an explicitly reported one-second assumption; invalid legacy rows are reported.

## Import a future cup trial

Finish recording and review the capture first. Choose a completed `trial.json`
through **Learn and compare DMP**, or use **Learn DMP from selected trial** in
Review. Set start/end in seconds from capture start; end=0 means the recording
end. A trial's first camera observation may occur after zero; choose a start at
or after that time. Replay consumes the preceding events before extracting the
selected interval, retaining the integration history and saved calibration.

The import uses the existing offline replay/fusion code without opening hardware.
All four arm channels plus calibrated EMG activation and a normalized grip target
must be available throughout the chosen interval. Missing/unreferenced channels,
stale inputs or reconnections stop the import. A cup trial must contain saved EMG
rest and strong-grip calibration before it can be fitted.
Select another continuous interval or repair the recording/calibration rather
than filling missing angles with zero. The source and derived files are kept
separate. Resampling and the selected source-time interval are recorded explicitly.

The six-channel cup-trial DMP contains four arm angles in radians, calibrated
`emg_activation` and `grip_target` in the range 0–1. Raw 4 kHz EMG remains in the
recording; the DMP receives the replayed, filtered activation on the common
resampling grid. EMG and grip share the arm movement phase, and grip playback
uses the existing finger position and speed limits. These normalized signals
estimate muscle intent and hand closure; they are not measured grip force in
newtons.

The fourth arm channel is **shoulder rotation proxy**, not validated
anatomical axial rotation. Comparison plots retain that label. Playback uses the
existing left CAD convention: shoulder flexion = 90° − estimated flexion,
rotation = −proxy, with abduction sign applied by the playback joint mapping.
The preview uses the left CAD model for either recorded arm; it is not a
side-specific anatomical validation. Reconstruction errors measure agreement
with estimated angles and normalized signals, not independent physical tracking
accuracy, measured force or task success. Synthetic exercises cannot establish
performance on participant recordings.
