# Camera mug pickup

## Run the simulated transfer

Choose **Robot → Show demos → Simulator demos → Cup transfer (V11)**. Christian’s V11 model supplies timing profiles. Inverse kinematics sets the reach and finger contact carries the cup. The arm starts down, moves the cup from the right circle (2) to the left (3), releases it and lowers again. Allow about 76 simulated seconds at the default settings. Space pauses, R restarts and Q exits. Activity reports the phases and checks. The last result is in `outputs/v11/cup/result.json`. See [twin replay](arm-twin.md#dmp-preview-and-future-work).

V11 shares the [two-table layout and arm measurements](lab-layout.md) with keyboard and live control. The model uses the existing [simulation meshes](../hardware/cad/README.md) with a 36 cm upper arm and 30 cm forearm. The recorded manual demonstrations establish direction and approximate poses. The controller still uses the existing learned profiles and simulated joints, including joints that could not be moved by hand during filming. No motor calibration is implied.

Adjust the table in **Simulation**, **Tools → DMP / manual joints → Run V11 DMP cup transfer** or the camera form. The advanced window repeats until Q. The direct demonstration is a separate baseline that can miss the cup.

## Camera preview

Open **Robot → Show demos → Camera demos → Camera mug pickup**. Choose **oak** for the front-facing OAK-D or **webcam** for a USB camera. You can also pick a recording in **Recorded video**. Leave **Run on the physical robot** unchecked. All inference runs on the PC with the bundled ONNX cup model.

1. Fix the camera in place. Put an empty mug on the pickup spot with good light and a clear view of its outline.
2. Click the center of the mug in the preview to mark the spot. Move the mug away and back to verify the gate. The circle turns green after four fresh detections of one mug in the zone.
3. Press **S** for the fixed V11 transfer. To use camera positions instead, press **C**, click the four white tabletop corners clockwise from the top left, click circle 3, then click the mug centre. Wait for green and press **S**. The simulator estimates pickup from the bottom centre of the detection box and maps both points to the tabletop. Keep its corners visible. A tilted cup, occlusion or incorrect dimensions can shift the estimate. Press **C** to start over. Press **Esc** to close the camera window.

The mark confirms a mug is at one repeatable location. Camera pixels do not generate robot joint angles. HT25 used OAK-D spatial detection and an AprilTag to obtain world coordinates. Its camera-driven DMP demo used human-pose progress. See [HT25 vision](https://github.com/MDU-C2/LIMB-HT25/blob/main/src/vision/README.md) and [HT25 camera DMP](https://github.com/MDU-C2/LIMB-HT25/blob/main/src/dmp_actuate_sequence_with_camera.py).

## V11 offline checks

Open **Robot → Show demos → V11 offline checks**. This window has no motor transport. It reads a successful local V11 simulation and never enables the physical arm. Choose **Simulate lab setup** to create a fresh run for the nominal table. Choose **Check saved path** to keep the last successful layout, including custom camera marks. A failed last run or a mismatched preview requires another simulation.

### Motor limits

Select a motor to see the first conflicting phase, time and number of affected steps. The table shows operator targets, intersected travel limits and peak speed. The V11 elbow and shoulder can reach 90° in simulation. The standard twin still limits them to 60° and 75° respectively. These model differences need review even if a virtual pose can be encoded.

The checker evaluates every command at 240 Hz. It converts positive V11 abduction to signed shoulder Z, then applies the signed calibration once. The hand uses five open-to-grasp interpolations driven by one simulated curl. The simulated RMS error compares the five arm and wrist targets with PyBullet positions sampled at 60 Hz. The longer timeline in `motor-path.csv` scales time to the speed caps only. It has no acceleration, load or collision guarantee.

**Example** uses invented zeroes, ranges and grip angles for offline testing. To check a measured profile, copy `outputs/v11/checks/calibration.example.json` and select the copy with **Calibration file**.

- Supply the five calibrated axis entries in `mapping`, or a relative filename for the existing [camera twin map](arm-twin.md). Each row specifies `sim_zero` and signed `sim_per_robot`.
- Supply `taught` bounds for every motor. Arm limits use operator degrees relative to the taught marks. The offline check assumes the marks coincide with boot zero. It does not load a live manual homing record. Wrist and hand limits use microseconds. A `host` and `channel` pair instead selects a local profile from `.aurora/robot-limits.json` without contacting the host.
- Enter the six reported firmware endpoints in `pwm`, in microseconds. Enter the five measured open and grasp angles in `fingers`, in logical servo degrees.
- Set `example` to false only on a completed local profile. No profile grants permission to run hardware.

### Virtual commands

The default dry run projects nine phase endpoints onto the existing mug sequencer. To inspect an independent taught plan, select **Taught plan**. The motor table always audits the full V11 trajectory. The virtual commands tab displays the selected nine-stage plan.

The in-memory bench replies immediately with synthetic boot, arrival, PWM and stop messages. Select a stage to see target CAN IDs, raw signed angles, speeds and little-endian payloads. The simulated acknowledgements do not test transport timing or prove finger contact. The nine endpoints omit the V11 preparation arc and return to rest. Never use the projection as a physical path.

### Robustness and video

**Run lab trials** uses the default 60 × 60 cm layout. The 45 standard simulations include a baseline, separate offset, diameter, mass, friction, table and joint tests, and 12 repeats with exact pickup coordinates. Each extra pair repeats identical random conditions with fixed and observed pickup XY. The planner starts from the configured marks or the supplied pickup XY. It uses a simulated tabletop range reading and estimates joint offsets from 24 stationary samples during preparation. The test inputs for joint bias, mass, friction and diameter are withheld from the controller. A trial fails on arm contact with either table. Placement error is meaningful only after a stable release.

During the approach the hand swings around the cup. A range measurement sets the height for both pickup and placement. The controller checks opposing finger contact before and after lift. If the cup is upright on the table and a side contact provides a nearby centre estimate, the hand can open, reposition and try once more. A second physics model checks clearance along the repositioning path. The original cup and contact history remain in the scene. The controller stops on a failed retry or sustained loss of grip during carry. Select a trial to see its retry or stop reason.

These feedback signals are simulated. The physical steppers still use manual homing and taught limits. The V11 controller does not issue hardware commands.

**Compare video** takes a local recording and start and end times in seconds. Optionally enter the first and last time the cup travels sideways. The film aligns these events manually with reach, transport and release. Separate time labels keep the original clocks visible. A human demonstration cannot establish robot tracking accuracy.

For a fresh output directory per experiment, use [local validation](validation.md). GUI results stay under `outputs/v11/checks`. The folder contains `audit.json`, `motor-path.csv`, `trials.csv`, `robustness.json`, `comparison.mp4` and its timing file. A new task replaces the corresponding result. The source recording is read-only.

## Physical playback after calibration

Use Motor controls to teach limits and record angles from the same physical marks used for homing. Recheck old plans if their boot pose differed from those marks. Keep the camera, pickup spot and drop-off fixed. Test the path unloaded before using an empty cup. Live playback requires fresh Orin motion sessions, joint estimates and the hand firmware's commanded PWM reports. Those outputs cannot confirm actual arm position or whether the fingers held the mug.

Create a local JSON file with:

- **pickup_center** as two normalized numbers, in image coordinates from the top left. For example, the center of the image is `[0.5, 0.5]`.
- **pickup_radius** as a fraction of the shorter image side, from 0.01 to 0.15.
- **waypoints** as a JSON object with these nine entries in execution order: `open`, `approach`, `lower`, `grasp`, `lift`, `transfer`, `place`, `release`, and `retreat`. Each entry maps motor names to measured angles in degrees. Use `elbow`, `updown`, `leftright`, `upper`, and optionally `wrist` for arm positions. Use `thumb`, `index`, `middle`, `ring`, and `pinky` in the open, grasp, and release entries. Open and release must match. Grasp must use the same fingers at greater logical angles.

### Manual homing and mug playback

1. Set **Arm travel** and speed caps before [manual homing](orin.md#manual-homing). Align all four marks and confirm. Wait for **Mug reference saved**, then close Motor controls with motion disabled. Leave the controllers powered and the arm stationary.
2. Select the plan in **Camera mug pickup** and choose **Run on the physical robot** on the same PC, SSH host and CAN interface. Check that the prompt says **manual home**. Press **E**, verify the physical marks, support, clear path and power cutoff, then press **Y** within ten seconds to enable. First hand enable after boot applies the configured startup pose.
3. Press **R** with stable detection to run once. **X** requests a stop and disables motion. Repeat homing before the next enable after playback, any intervening arm enable or an arm board restart.

The arm targets are operator degrees from the confirmed zero. Playback loads the current taught profile, applies the boot travel cap from homing and uses at most 1°/s or the lower joint cap. Wrist and finger limits still use PWM. See the [elbow conversion example](orin.md#manual-homing).

The separate local record in `.aurora/joint-memory/mug-home/` holds signed counts, scales, offsets, caps and both disabled controller challenges. Orin checks the challenges at enable. The desktop checks fresh counts and scales for all four joints at enable and again before opening the hand. An interrupted homing attempt blocks playback until a new confirmation. A connection with no homing record retains the **firmware boot** workflow. Never approve that prompt for a different reference. A missed step or physical slip can leave all counters unchanged.

The desktop saves [joint history](orin.md#review-the-last-joint-positions) for review. A saved pose never replaces the taught plan, the physical reference check or the live camera gate.
