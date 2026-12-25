# Camera arm twin

Open **Robot → Show demos → Camera demos → Camera arm twin**. PyBullet puts the simulator target on the left and the camera estimate on the right. Both models face the viewer and use the [LIMB1 reference torso mesh](https://github.com/KarlFallman/LIMB1/tree/main/sim/inmoov). The mesh represents the legacy torso.

## Choose an OAK-D depth mode

Use **Robot → Show demos → Camera demos → Compare OAK-D modes** with other previews closed. Keep the arm and camera still, with all four landmarks visible. No Orin connection, axis map or joint limits are needed. Allow about two minutes. Activity reports the results after each trial.

The live twin and **Record OAK-D RGB + depth** share the depth selector. Saved stereo sessions use their recorded mode on replay. The selector has no effect on a plain RGB video.

| Mode | Stereo input | Requested fps | Subpixel bits | Filtering |
| --- | --- | ---: | ---: | --- |
| Performance | 640×400 | 25 | 3 | 3×3 median |
| Balanced (default) | 640×400 | 25 | 3 | Median, temporal, adaptive display smoothing |
| High accuracy | 640×480 | 12 | 5 | Spatial, temporal, adaptive display smoothing |

Depth aligns to 640×480 colour. All three profiles check left/right consistency. On the OAK-D Lite over USB 2, native stereo at 25 fps paired only 7 of 140 frames in the initial check. The lower rate keeps the high-resolution profile usable. Display smoothing gives more weight to fast changes and resets after a tracking gap. Physical checks and calibration use angles before display smoothing. They still depend on the chosen depth filters.

Each session uses its measured upper arm and forearm spans as references. Deviations beyond 27%, 20% or 16% respectively reject the pose. These provisional tolerances guard against depth outliers. They do not set mechanical travel, and the measured spans are between visual landmarks.

### Stationary OAK-D Lite run, 16 December 2026

Each mode ran for 12 seconds after four seconds of warmup with background cup detection. Angle columns show shoulder lift / elbow bend standard deviation. Depth columns show shoulder / elbow / wrist standard deviation. Processing time starts at host frame receipt and excludes rendering and asynchronous cup inference.

| Mode | Valid / received | Valid fps | Before smoothing (°) | Display (°) | Depth (mm) | Processing p95 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Performance | 299 / 299 | 24.92 | 2.12 / 2.71 | 2.12 / 2.71 | 7.3 / 5.4 / 7.8 | 47 |
| Balanced | 285 / 285 | 23.75 | 1.47 / 2.30 | 0.81 / 1.31 | 4.8 / 5.2 / 5.9 | 90 |
| High accuracy | 144 / 144 | 11.99 | 2.22 / 3.61 | 1.51 / 2.68 | 5.1 / 8.6 / 12.5 | 110 |

Balanced gave the steadiest estimates in this setup. Performance had the shortest processing delay. The test measures repeatability in one pose. Absolute accuracy, motion lag and occlusion recovery require separate tests.

## Record and replay OAK-D RGB and depth

Open **Robot → Show demos → Camera demos → Record OAK-D RGB + depth**. Use the suggested new folder or choose a destination. Click **Run**, frame the lowered arm in the colour and depth previews, then click **Start recording**. Hold the resting pose briefly and perform the movement. Click **Stop and save** and wait for the saved frame count in Activity.

Keep the entire folder together when moving or copying a recording. In **Camera arm twin**, browse for its **video.mp4** and click **Run** with the defaults. Replay reads the adjacent **meta.json**, timestamp files and lossless 16-bit depth maps. The camera can be unplugged. A video copied alone uses RGB estimation.

AURORA saves pairs within 20 ms on the OAK device clock. The first valid pose sets the lowered reference. Stereo estimates shoulder lift and elbow bend. Sideways motion and grouped finger curl still use RGB. Missing joint depth holds the previous pose. The recording can be replayed repeatedly without connecting to Orin.

## Replay a robot video

Browse for a MOV or MP4 under **Robot video**, leave the other fields at their defaults and click **Run**. AURORA renders each frame locally, then loops the recording next to the simulated arm. Space pauses or resumes, R restarts and Esc closes the preview.

Use a front view of the orange arm with the thumb to the viewer's left of the palm. Green marks show the arm and amber marks follow visible dark finger silhouettes. The model approximates motion in the image plane with a fixed wrist orientation. The thumb and two finger groups use visible curl estimates. Overlapping fingers can share a trace. Hidden cues hold their last estimates. A single video cannot establish physical depth or individual joint angles. Replay runs offline.

## Set up the front camera

1. Mount the OAK-D in front of the robot, level and centered on the torso. Frame the orange shoulder, elbow, wrist and palm, leaving room for the arm to reach toward the lens. The camera preview is unmirrored, so the physical arm appears on the right.
2. Leave **Tracking source** at **robot**, leave **Connect to the physical arm for playback** off and click **Run**. Start with the arm hanging in its reference pose. The preview labels the four landmarks and uses matched stereo depth at the shoulder, elbow and wrist to estimate shoulder lift and elbow bend. A reach toward the lens moves along simulator depth.
3. Keep the links visible throughout the reach. If the joints overlap or stereo depth is missing, the model holds its last estimate and marks tracking stale. Wrist twist and finger angles require separate measurements.

**Preview without camera** opens the simulator controls without an OAK-D or Orin. **Recording** opens the human MediaPipe preview used for data collection. **Save comparison CSV** optionally saves simulator targets and camera estimates for review.

## Read the overlay

Live robot tracking and video replay draw green arm links, amber traces for visible fingers and blue boxes with cup confidence. The camera-side hand estimates the thumb, index/middle and ring/little finger groups. Hidden groups hold their previous curl. A single cup with valid centre and shoulder depth also appears as a blue cylinder on the camera side. Its approximate location assumes a level front camera. The marker disappears when the observation is ambiguous or missing.

By default sliders change the simulator target. Sending a single physical step requires **Enable motion** and **Send selected joint**. The camera compares shoulder lift and elbow bend with the target. Finger and cup estimates are visual feedback. Taught transfers use the pickup area and saved waypoints.

## Check repeatability without commanding a move

**Joint memory…** opens the [last controller outputs](orin.md#review-the-last-joint-positions).
In live mode **Camera − CAN estimate** compares shoulder lift and elbow bend
in simulator degrees. The camera cannot independently measure every joint.

For an optional return check use the existing AprilTag 36h11 sheet. Attach
ID 0 to a rigid fixture and ID 1 near the wrist. Keep the camera fixed,
both tags visible and the arm markings clear. Enable **Wrist tags** in the
OAK-D robot view. This check also works without a CAN connection.

1. With motion disabled and the arm stationary at the marked reference,
   select **Set tag baseline**. The baseline uses the median of five fresh
   stereo observations of the vector from tag 0 to tag 1.
2. After an independently supervised, unloaded return to the same marks,
   disable motion, wait for the tags to settle, then choose **Record return**.
   Repeat for each trial. The controls only record observations.
3. Inspect the CSV in `outputs/reference-checks/`. It records UTC time, the
   tag vector, distance from baseline, sample spread in millimetres and
   available fresh arm estimates. A blank angle means no paired report.

Displacement during a move is expected. Compare only like poses. Changes in
camera angle, marker alignment or depth quality can mimic drift. This check
cannot identify a missed motor step or authorize motion. Toggling tags off
ends the current series. The next baseline starts a new file.

## Physical control

Close Motor controls before connecting the twin. Use the same **Orin SSH host**
and **CAN interface** as the [taught limits](orin.md#teach-travel-limits).
The JSON axis map needs `leftright`, `updown`, `upper`, `elbow` and `wrist`.
Each entry contains `sim_zero` (the simulator angle at the chosen reference)
and `sim_per_robot` (signed simulator degrees per operator degree).

| Mode | Reference for the arm map and camera capture |
|---|---|
| Single joint or Follow slider | Controller boot zero |
| Mug plan after [manual homing](mug-pickup.md#manual-homing-and-mug-playback) | Confirmed physical marks |
| Mug plan without a homing record | Controller boot zero |

Select **Connect to the physical arm for playback** and capture the matching
reference. Physical control requires fresh RGB and stereo estimates. For a
single move, select **updown** or **elbow**, set the simulator target, confirm
the area is clear and select **Enable motion → Send selected joint**.
Both estimates must be within 5° of the target. **Stop** or **Esc** disables motion.

For mug playback, select the taught plan. Camera mug pickup and the twin
share the same zero, taught ranges and travel caps.

Keep the marked pickup and drop-off fixed. The target arm displays the current commanded waypoint. If the camera estimate becomes stale during the transfer, the twin requests a stop. Verify all landmarks over the intended path first. A mug can hide the palm. The twin rejects a plan if any mapped angle falls outside the simulator's joint limits.

## Follow a slider

1. In **Preview without camera**, use **Create / edit axis map** to enter verified signed scales and simulator angles at the boot pose. Save the JSON and select it in the launch form. Empty scale fields require a value. Never guess a direction.
2. Use **robot** tracking and the physical connection without a mug plan. Capture the reference at boot zero, select a taught joint and enable motion. With **Follow slider** off the original single-step workflow stays available.
3. Turn on **Follow slider** and drag the selected shoulder lift or elbow slider. While held, the requested angle updates continuously. Release requests a stop even if the target is farther away. The slider remains at the requested position. Compare it with the camera estimate. Releasing the mouse, losing focus or stopping does not guarantee that the hardware has stopped. Keep the independent cutoff available.
4. Leave **Camera trim** off during initial checks. It is experimental. After five fresh estimates it can adjust a held target by up to 0.5 operator degrees. It uses half of the mean CAN versus camera discrepancy outside a 0.3° deadband. Verify direction and accuracy first. A blocked view, stale estimates or excessive disagreement interrupt following. Stop and verify the arm before re-enabling.

The twin limits following to 1°/s and keeps each incremental target within 5° of both estimates. The manual panel uses the selected speed cap. Each axis allows one outstanding update. Orin stops the stream if updates expire, feedback stalls or the joint estimate makes no progress. The acknowledgement confirms helper submission only. Neither CAN step counts nor commanded PWM measure physical motion.

## Refine calibration

Capture the reference once, then use **Sample calibration** with motion disabled and the arm stationary. Collect at least three distinct stable poses over a span of at least 5° per observed joint, including zero. Use the existing single-step controls between samples. Wait until motion is disabled and the estimate is steady. Recapturing the reference clears samples. A fit estimates signed simulator degrees per reported motor degree through the boot reference. Inconsistent fits are rejected. **Review / save map** writes a separate file for the next launch. Check the fit on additional poses before relying on it. The model cannot detect skipped steps or compensate for all loads.

## Reading the controller estimates

In live mode the right column compares each fresh controller estimate with the simulator target using the signed axis map. Only axes in the current session can report. The four arm values come from CAN angle reports. The wrist estimate comes from commanded PWM. Missing, invalid and expired reports show a dash. The log adds separate `can_est_*` and `can_error_*` columns. These values never replace the camera measurements or drive a correction. For a simulation-only check of all ten motors, use [V11 offline checks](mug-pickup.md#v11-offline-checks).

## DMP preview and future work

Run **Robot → Show demos → Simulator demos → Cup transfer (V11)** once. After a successful transfer, open **Camera arm twin** with physical control off and choose **V11 replay**. Select **Preview without camera** to watch offline. The target arm replays simulated joint states, wrist rotation and commanded finger curl from the latest run if it passed. Keep `preview.npz` and `result.json` together. Replay checks the file hash, lab dimensions and table settings before loading. The camera side shows observations when available. A recovered transfer retains the original attempt, reopening and repositioning in its preview. The comparison view isolates the arm and torso. The original demo includes [both tables and the cup](lab-layout.md). Regenerate previews that predate the current arm measurements. V11 extends the simulator elbow and shoulder lift to 90° for the down pose. Hardware limits are unchanged.

Use **Arm DMP** in the twin to replay Christian's saved four-joint cup trajectory from **Chrsitian-DMP**, commit **262c01cf**. This replay contains arm commands only. For a fitted trial use **Tools → DMP / manual joints → Learn and compare DMP**, then **Load DMP folder** in the twin. Saved grip channels animate the target hand. The preview reports any joints limited by the simulator.

With live robot tracking, **Learn from replay** compares a completed synchronised demonstration with the original DMP. It updates only the preview, using 20% of the shoulder lift and elbow residuals and limiting cumulative adjustment to ±1°. It rejects missing coverage and errors above 5°. Synchronisation is manual. **Replay** uses the adjustment, **Reset learning** clears it and closing the twin discards it. No-camera mode supports playback only.

Future work includes physical validation of streaming and trim, direction and load dependent calibration, observing additional joints, automatic trial alignment and physical DMP playback. Use the existing taught transfer for a fixed pickup location. The saved cup DMP has no grasp confirmation.
