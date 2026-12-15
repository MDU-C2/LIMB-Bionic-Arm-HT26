# Camera arm twin

Open **Robot → Show demos → Camera demos → Camera arm twin**. PyBullet puts the simulator target on the left and the camera estimate on the right. Both models face the viewer and use the [LIMB1 reference torso mesh](https://github.com/KarlFallman/LIMB1/tree/main/sim/inmoov). The mesh represents the legacy torso.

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

## Physical control

Teach software limits in the motor panel before using the twin. Create a joint calibration file in JSON format with entries for `leftright`, `updown`, `upper`, `elbow`, and `wrist`. Each entry has `sim_zero`, the simulator angle at physical boot zero, and `sim_per_robot`, the measured signed simulator degrees per physical operator degree.

Enter the **Orin SSH host** and **CAN interface** such as `can0` for the physical connection. With **Connect to the physical arm for playback** checked, capture the reference at boot zero. Physical control requires a fresh RGB and stereo estimate. Select **updown** or **elbow**, set its simulator target, confirm the area is clear, and click **Enable motion → Send selected joint**. The camera and CAN estimate both have to be within 5° of the requested physical position. The move is explicitly submitted and uses the existing taught limits and watchdog. **Stop** or **Esc** disables motion.

To use the twin alongside the fixed-spot mug transfer, select the [taught mug plan](mug-pickup.md) in the same form. Keep the marked pickup and drop-off fixed. The target arm displays the current commanded waypoint. If the camera estimate becomes stale during the transfer, the twin requests a stop. Verify all landmarks over the intended path first. A mug can hide the palm. The twin rejects a plan if any mapped angle falls outside the simulator's joint limits.
