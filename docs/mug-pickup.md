# Camera mug pickup

## Run the simulated transfer

Choose **Robot → Show demos → Simulator demos → Cup transfer (V11)**. Christian’s V11 model supplies timing profiles. Inverse kinematics sets the reach and finger contact carries the cup. The arm starts down, moves the cup from the right circle (2) to the left (3), releases it and lowers again. Allow about 72 seconds. Space pauses, R restarts and Q exits. Activity reports the phases and checks. The last result is in `outputs/v11/cup/result.json`. See [twin replay](arm-twin.md#dmp-preview-and-future-work).

The two tables and orange torso approximate the photographed rig. The torso is visual only. The default white tabletop is 66 by 56 cm with its rear edge 28 cm ahead of the shoulder. The shoulder sits 81 cm above model zero and the tabletop at 42.5 cm, a 38.5 cm drop. The default cup is a 100 g cylinder, 8 cm wide and 10 cm high. These values are simulation assumptions. Adjust the table in **Tools → DMP / manual joints → Run V11 DMP cup transfer** or the camera form. The advanced window repeats until Q. The direct demonstration is a separate baseline that can miss the cup.

## Camera preview

Open **Robot → Show demos → Camera demos → Camera mug pickup**. Choose **oak** for the front-facing OAK-D or **webcam** for a USB camera. You can also pick a recording in **Recorded video**. Leave **Run on the physical robot** unchecked. All inference runs on the PC with the bundled ONNX cup model.

1. Fix the camera in place. Put an empty mug on the pickup spot with good light and a clear view of its outline.
2. Click the center of the mug in the preview to mark the spot. Move the mug away and back to verify the gate. The circle turns green after four fresh detections of one mug in the zone.
3. Press **S** for the fixed V11 transfer. To use camera positions instead, press **C**, click the four white tabletop corners clockwise from the top left, click circle 3, then click the mug centre. Wait for green and press **S**. The simulator estimates pickup from the bottom centre of the detection box and maps both points to the tabletop. Keep its corners visible. A tilted cup, occlusion or incorrect dimensions can shift the estimate. Press **C** to start over. Press **Esc** to close the camera window.

The mark confirms a mug is at one repeatable location. Camera pixels do not generate robot joint angles. HT25 used OAK-D spatial detection and an AprilTag to obtain world coordinates. Its camera-driven DMP demo used human-pose progress. See [HT25 vision](https://github.com/MDU-C2/LIMB-HT25/blob/main/src/vision/README.md) and [HT25 camera DMP](https://github.com/MDU-C2/LIMB-HT25/blob/main/src/dmp_actuate_sequence_with_camera.py).

## Physical playback after calibration

Use the AURORA motor panel to teach the limits and record angles for the same boot reference, with the camera, pickup spot, and drop-off fixed. Test the path unloaded before using an empty cup. The live playback requires fresh Orin motion sessions, joint estimates and the hand firmware's commanded PWM reports. Those outputs cannot confirm actual arm position or whether the fingers held the mug.

Create a local JSON file with:

- **pickup_center** as two normalized numbers, in image coordinates from the top left. For example, the center of the image is `[0.5, 0.5]`.
- **pickup_radius** as a fraction of the shorter image side, from 0.01 to 0.15.
- **waypoints** as a JSON object with these nine entries in execution order: `open`, `approach`, `lower`, `grasp`, `lift`, `transfer`, `place`, `release`, and `retreat`. Each entry maps motor names to measured angles in degrees. Use `elbow`, `updown`, `leftright`, `upper`, and optionally `wrist` for arm positions. Use `thumb`, `index`, `middle`, `ring`, and `pinky` in the open, grasp, and release entries. Open and release must match. Grasp must use the same fingers at greater logical angles.

Select the plan in **Camera mug pickup** and choose **Run on the physical robot**. Check the arm is at its calibrated firmware boot reference and the path is clear. Press **E** to enable the Orin motion session. The first enable after hand ESP32 boot applies its configured startup pose. Press **R** with a stable live detection to run once. **X** requests a stop and disables motion. Exiting closes the session.
