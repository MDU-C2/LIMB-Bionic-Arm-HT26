# Run the physical LIMB arm

The Control Center runs on the PC. A private Ethernet link connects the PC to
Orin. Orin sends CAN frames through its transceiver to the ESP32 controllers for
the shoulder, elbow, and hand/wrist. The sensor kit and camera connect to the PC
for recording and simulation. The shoulder controller can read the SPI encoders
and forward elbow feedback in its encoder mode.

## Copy the offline kit to Orin

In **Robot**, enter the Orin SSH host and password or use an SSH key. With the
live panel closed, open **Show setup and diagnostics** and click **Install offline kit on Orin** to copy and verify
the current kit directly over the local connection.

For manual file transfer:

1. On the PC, open **Robot → Show setup and diagnostics → Export offline Orin kit**. Copy
   the newly exported ZIP from `outputs/` by USB or over the local link.
2. In an Orin terminal signed in as the account the PC will use, go to the
   folder with the ZIP. Extract it and check the CAN interface.

   ```sh
   python3 -m zipfile -e AURORA-Orin-Offline.zip "$HOME/aurora-orin"
   python3 "$HOME/aurora-orin/robot_link.py" status --interface can0
   ```

   The ZIP uses only Python 3.8 or newer, Linux SocketCAN, and `ip` from
   iproute2. Orin keeps its current operating system and needs no internet or
   Python package installation. The app, recordings, simulation and
   ESP-IDF toolchain live on the PC.
3. If CAN is already configured at 1 Mbit/s in normal mode, continue to the
   local connection below. On the Jetson AGX Orin Developer Kit, disconnect
   motor power, close the live panel and click **Robot → Start CAN**. This
   loads the Linux CAN drivers and sets the CAN0 header pins after a reboot.
   For manual setup, check the Jetson board and device tree
   against `agx_setup_can.sh` in the kit. The script changes hardware pinmux
   and is specific to the supported Jetson AGX Orin configuration. For that
   configuration, with the appropriate admin permissions, run
   `sudo sh "$HOME/aurora-orin/agx_setup_can.sh" can0` and check status again.
   Repeat the status check after restarting Orin. The setup command changes
   the running system. The script checks the device-tree controllers and needs the system's
   `busybox devmem`, kernel module tools and `ip`.

## Connect the PC locally

1. Connect the PC and Orin to the same private Ethernet network or use a
   configured direct Ethernet or USB network link. Use the actual Orin IP or a local SSH
   alias. Its address can be checked with `ip -br -4 address` on Orin.
2. Use an existing SSH server on Orin. On the PC, confirm the host key against
   Orin and verify that regular `ssh user@host` works. In **Robot**, enter the
   Orin password if that is how you signed in. Enter `user@host` in the
   SSH host field, including your Orin username. On Windows, AURORA fills in
   both fields from `.aurora/preferences.json`. Edits save automatically in plain
   text. Clearing the password removes it from the file immediately. Changing
   or clearing the host also clears the password. Leave it blank for SSH key login. If the
   server is unavailable, the status and elbow tools can still run from the
   Orin terminal. Prepare the SSH server from the local system image or
   offline packages before using the desktop link.
3. In **Robot**, enter the same SSH address or alias and the CAN interface.
   Click **Check CAN status**. Look in **Activity** for the
   state, bitrate and error counters. This check reads Orin's interface
   without sending CAN frames.

If the interface needs restarting, physically disconnect motor power and choose
**Robot → Show setup and diagnostics → Restart CAN**. An open motor panel pauses
while CAN restarts and reconnects when the operation finishes. The panel uses the
boot reference until you optionally set a new 0°. For an SSH disconnect outside setup, use
**Reconnect Orin** in the motor panel. Serial monitor can stay open.
The account on Orin needs
permission to reconfigure CAN over sudo. On the AGX Orin, restarting CAN0 brings
CAN0 and CAN1 down, reloads `mttcan`, then configures only CAN0 at 1 Mbit/s.
Activity shows the commands, transmit queue, and resulting controller state.
Run **Check CAN feedback** afterward to confirm frames return.
An empty Linux queue means zero outstanding packets in the queue reported by
`tc`. The CAN controller's `berr-counter` and cumulative error totals are
separate readings that may persist across a down/up. Check that the bus remains
ERROR-ACTIVE and that the error counters stay steady before restoring motor power.

## Flash the right ESP32 from the PC

Disconnect motor power. Plug in one ESP32 over USB, select its project and serial
port under **Robot → Show setup and diagnostics → ESP32 firmware**, then choose **Build**, **Flash**, and
**Serial monitor** as needed. Prepare ESP-IDF on the PC before going offline.

**Serial monitor** opens a separate window for the ESP32's USB output at 115200 baud.
Keep it beside the motor panel while testing, or hide it and return with
**Show serial monitor**. Use **Stop monitoring** in that window to free the port
and **Open saved log** to view the recorded output. The elbow firmware logs
an acknowledged CAN transmission at most once per second, plus TWAI error
counters when sending fails. A bus acknowledgment means another CAN node
received the frame. Check feedback separately to see what Orin received.

| What you are doing | Project |
| --- | --- |
| Verify the elbow CAN round trip with STEP held idle | `elbow_can_test` |
| Test an unloaded elbow with angle estimated from motor steps | `elbow_open_loop_test` |
| Flash the installed elbow board for encoder-free CAN control | `robot_elbow_module` |
| Use the shoulder ESP32 for its three steppers | `robot_shoulder_module` |
| Use the hand/wrist ESP32 with the servo hardware | `robot_hand_motor_module` |

Use the [robot firmware guide](../firmware/robot/README.md) to check each target,
build profile, and calibration requirement. In particular, in the tracked
shoulder open-loop profile the angles are estimated, and elbow SPI feedback is
unavailable. The calibrated elbow profile requires the measured calibration for
the installed assembly.

Live motor commands on Orin wait for a SocketCAN transmit confirmation before
another frame is queued. A timeout ends the session and prevents further motion
commands. The confirmation shows CAN transmission, and joint feedback or an
explicit STOP acknowledgement is needed to verify the receiving controller's
response. If a timeout leaves packets pending, close the panel and power off
the motor drivers before restarting CAN.

## Check one controller at a time

Use **Check CAN feedback** to listen for three seconds. Activity shows the link
settings and transmit queue before and after the capture, all selected angle IDs,
frame counts, sample payloads, and decoded CAN error classes. **Check CAN status**
shows a point-in-time link and queue snapshot. Both commands run over SSH
without requiring an updated offline kit. Keep the ESP32s and transceivers powered.
Drag the divider above **Activity** to resize it. **Open logs** opens the saved
session logs so you can compare results from two PCs.
The motor panel includes shoulder, elbow, wrist and fingers. Arm jog uses fresh
angle feedback and works from the boot reference as soon as feedback arrives.
Jogging, grouped targets and live demo waypoints use the same direction
convention. Elbow, shoulder left/right and upper-arm rotation are inverted
at the CAN boundary. For the wrist and fingers, the row shows the controller's current
PWM and calibrated pulse limits. PWM is a commanded output, not measured position.

1. With `elbow_can_test` flashed and the joint disconnected from motor power,
   open **Show setup and diagnostics** and run **Elbow echo test (test firmware)**. Look for matching replies and unchanged error
   counters in Activity. If no reply appears, check the firmware, both
   transceivers, common ground, CANH/CANL and termination with power off.
  For the two-node test, use a powered CAN transceiver at each end. The
  AGX Orin CAN0 header uses J30 pin 31 for CAN0_DOUT and pin 29 for
  CAN0_DIN. With both ends powered off, expect about 60 Ω across CANH
  and CANL on a bus with two 120 Ω terminations.
2. Use **Practise bench controls** on the PC or choose **Open AURORA motor panel**
   to connect to Orin and listen for shoulder and elbow angles. The live panel sends its CAN helper over the local SSH link. Use the
   encoder-free shoulder and elbow bench firmware, an unloaded and supported
   arm, and a physical power cutoff.
3. Optionally click **Set current pose as 0°** with the arm stationary. This
   sets the reference for axes with fresh feedback without moving the arm.
   An ESP32 restart or connection loss returns the panel to the boot reference.
4. Precision jog finishes the current step on release. For smooth motion, teach
   limits and confirm the reference, then choose **Continuous arm jog (hold to move)**.
   Hold a direction button or key, or hold keys for different joints together.
   Release requests a stop on that joint. Losing focus requests a stop on all held
   joints. Arm speed must be at least 0.5°/s for continuous jogging. Use precision
   mode when teaching limits or working in steps. Servo controls remain separate.
   Enter an angle and press **Enter**, or click
   **Send entered targets** to send all filled rows. **Open hand** and
   **Close hand** send the five finger targets without requiring arm angle
   feedback. For individual finger positions, edit the corresponding row.
   The close preset leaves the thumb at 0° as in Christian’s demo.
   Each servo also has **−10 µs** and **+10 µs** PWM jog buttons. **Cable calibration**
   enables stepwise jog across the driver's 500–2500 µs electrical envelope.
   Release cable tension before using the wider range and use the readout to note
   endpoints. Flash the updated `robot_hand_motor_module` for PWM feedback and jog.

   The **Arm travel** and **Speed cap** fields default to ±10° from the
   ESP32 boot pose and 1°/s. You can raise them after flashing the updated
   shoulder or encoder-free elbow firmware. The desktop limit is ±60° from boot
   for shoulder axes and ±90° for elbow, and the desktop speed cap is 10°/s.
   The open-loop firmware retains its pulse-generation and driver speed bounds.
   Each joint row sets a requested speed. Panel zero shifts the displayed angle
   while the desktop travel bounds remain relative to boot.
5. Check that the joint stopped after **Stop**. **Esc** requests **Stop all**.
   If the connection drops or the
   joint fails to stop, use the physical cutoff. Orin attempts to send STOP
   when the desktop goes away or feedback becomes stale. Confirmation is
   at the joint. A working CAN path is required for STOP to reach the ESP32.

## Enable motion after power-on

Flash the matching shoulder, elbow and hand projects before using the live
panel or physical demo. The GUI uses the current Orin helper over SSH.
Each ESP32 boots without accepting movement and reports a new session
challenge. Ordinary targets left in the CAN queue cannot enable it.

With the arm supported at its reference, select **Enable motion** in AURORA
and confirm the prompt. The first hand enable after boot applies the
configured startup pose. Before enabling, the hand emits no servo pulses.
The motor panel waits for acknowledgement from every selected ESP32 before
sending a target. TCP/SSH or CAN recovery never resends an old target.

The firmware stops accepting targets after one second without an Orin
keepalive, on CAN bus-off, or when motion is disabled. Steppers stop their
current move and the hand stops its PWM ramp, holding its last commanded
output. Reopen the live panel if the session is lost and enable again
only after checking the pose. Use the independent motor-power cutoff for
an electrical fault. The watchdog does not measure current or joint
position.

## Check an unresponsive elbow or hand

The open-loop elbow reports state and signed completed STEP counts on
`0x4A5`. **Check CAN feedback** and the live panel show the count from boot.
After a clean STOP, a new target starts from the last count and the previous
target stays cancelled. If the controller reports a lost estimate or an
older firmware reports a latched STOP, restore the supported elbow to its
reference before restarting the ESP32.

The elbow's estimated angle divides completed pulses by the configured
steps per degree (motor steps per turn × microsteps × reduction ÷ 360).
The configuration assumes 200 steps per turn, 1/32 microstepping and a
15:1 reduction. Counts can help compare against a measured displacement,
but cannot detect missed motor steps.

The updated hand firmware reports its commanded PWM on `0x4A4`. Its serial
monitor identifies the firmware on boot and logs incoming wrist and finger
targets, servo driver errors, and failures to queue PWM reports. CAN
transmit confirmation on Orin does not identify which device acknowledged
the frame or verify that the servo moved.

## Teach travel limits

At your repeatable stationary pose, use **Set current pose as 0°**. This
captures every enabled joint with current angle or PWM data. The wrist uses
signed degree targets relative to that pose, within its configured output
range. Zero it between the endpoints if you need both directions.

Open **Teach limits**, select the joint, enter **Min °** and **Max °**, and
click **Save entered limits**. The first zero establishes the arm limit
reference. Use **Confirm arm reference** only when the arm is at that
reference pose. The elbow and shoulder left/right take nonnegative targets.
The shoulder left/right still has its existing 60° boot travel cap.
Choose an axis, jog it slowly, then use **Set min** at the negative end or
**Set max** at the positive end. Leave clearance before each physical end of
travel. A new range saves as soon as both ends are set. Other axes remain
available while the controls are open.

**Arm targets in steps** switches all four stepper targets to whole STEP
pulses. The panel uses each board's reported scale and applies the same
travel and speed limits. The wrist and fingers use degree targets and
small PWM jogs in the matching logical direction. Arm ranges are saved in
degrees from the calibration reference; servo ranges use commanded PWM. The newer hand
firmware reports the pulse it is sending, without measuring finger position.
Older hand firmware can still use timed angle commands and hand poses before
teaching servo limits. PWM jog and taught servo bounds require pulse reports.

The ranges stay local to the PC and the selected Orin host and CAN interface.
Reconfirm the arm reference after a CAN reconnect or an ESP32 reset, a stall
or manual movement. **Set current pose as 0°** changes target coordinates
while the calibration reference stays fixed. The configured arm travel cap
still applies while teaching and during normal operation. Firmware startup
poses are unchanged. Keep the physical cutoff available.

The live thumbs-up demo starts at firmware zero. If you have taught arm limits,
start it with the arm in the same physical reference pose you used to teach
them. The demo checks arm and wrist targets before starting and restricts its
finger poses to the taught ranges.

## Run the thumbs-up demo

1. In **Robot**, open **Show demos → Preview thumbs-up** to see the sequence and check its targets.
2. For the physical arm, connect to Orin over SSH from the Robot tab.
   The sequence needs encoder-free shoulder and elbow firmware that echoes
   STOP tokens, and hand firmware that implements wrist and finger STOP.
   The matching projects in this branch are `robot_shoulder_module`,
   `robot_elbow_module` and `robot_hand_motor_module`.
3. Use **Check CAN feedback** and the manual bench to verify the configured
   directions and clearance. Support the unloaded arm and put lift, upper
   rotation and elbow at the ESP32s' boot reference. Verify the wrist is at
   its logical 0° and that the fingers can open and close freely.
4. Open **Open live thumbs-up** and then **Start live demo**. The app opens
   the fingers, moves one arm axis at a time, rotates the wrist out and
   back, then makes the gesture. Upper rotation returns to 0°. Shoulder
   left/right stays out of the sequence. Use **Stop demo** or **Esc** to
   abort. Confirm at the arm and use the physical cutoff if needed.

The Orin checks fresh angle estimates and matching STOP tokens before
advancing between arm axes. Wrist and finger moves are timed. Restore the
start pose before another run. Live sensors, recordings and DMP playback
drive the PC simulation.
