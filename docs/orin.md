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
angle feedback and requires an enabled session. For an arm away from the
marks, use [manual homing](#manual-homing) before normal motion.
Jogging, grouped targets and live demo waypoints use the same direction
convention. Elbow, shoulder left/right and upper-arm rotation are inverted
at the CAN boundary. Wrist and finger rows show the commanded pulse width
and its logical angle. The controller does not measure finger position.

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
3. For an existing arm calibration, use [manual homing](#manual-homing) to
   align the marks. For initial setup, see [Teach travel limits](#teach-travel-limits).
   A disconnect or controller restart requires a fresh reference check.
4. Precision jog finishes the current step on release. For smooth motion, teach
   limits and confirm the reference, then choose **Continuous arm jog (hold to move)**.
   Hold a direction button or key, or hold keys for different joints together.
   Release requests a stop on that joint. Losing focus requests a stop on all held
   joints. Arm speed must be at least 0.5°/s for continuous jogging. Use precision
   mode when teaching limits or working in steps. Servo controls remain separate.
   Enter an angle and press **Enter**, or click
   **SEND ENTERED TARGETS** to send all filled rows. **Open hand** and
   **Close hand** apply to enabled fingers, including the thumb. Taught
   endpoints and the working zero constrain each finger. The wrist stays separate.
   **+ target** increases the logical angle by reducing the PWM pulse by 10 µs.
   **− target** increases the pulse by 10 µs. During teaching, **Use extended
   PWM range** allows jogging within the 500–2500 µs electrical envelope.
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

## Manual homing

Use **Robot → Practise bench controls → Manual homing…** to rehearse offline.
The preview uses simulated angles. It never writes to the limit profile.

On the physical bench, manual homing aligns the four arm steppers to the
**same marks used to teach the limits**. This mode requires updated shoulder
and elbow open-loop firmware with signed STEP reports, motion sessions and
STOP replies. The panel loads the Orin helper over SSH. The wrist and fingers
receive no enable or target during homing.

1. Keep normal motion disabled. Open **Robot → Open AURORA motor panel**.
   Close Teach limits. Wait for live feedback on all four joints.
   Check **Arm travel** (default ±10° from boot), the global speed cap and
   **Joint caps…**. Keep the arm supported, unloaded and clear of people and
   obstacles. Verify the independent power cutoff using the lab procedure.
2. Select **Manual homing…**, check the bench conditions and select
   **Start manual homing**. The previously taught limits cannot protect the
   unreferenced arm. Use only a verified clear path to the marks. If the
   direction or clearance is uncertain, stop and follow the lab recovery procedure.
3. Hold **−** or **+** on one row. The displayed angles use operator signs
   from controller boot. Orin limits the requested speed to the lowest of
   1°/s, the panel cap and that joint's cap. Each press allows at most 2°
   of commanded travel, with successive targets up to 0.2° ahead.
   Releasing, leaving the button or losing focus requests STOP.
   Wait for the matching STOP reply and at least 0.6 s of stable step counts.
   **Esc** or **STOP ALL • Cancel** exits without confirming a new reference.
4. When stationary, compare all four physical marks and tick the matching
   boxes. Moving another joint clears the checks. Select **Confirm arm reference**
   to finish. This disarms homing and sets both the working zero and the limit
   reference for all four joints in this Motor controls session. It preserves
   the original saved limits. A row marked **Not taught** still needs calibration.
5. Leave motion disabled and choose your next task. There is no need to
   select **Set current pose as 0°** again.
   - For [mug playback](mug-pickup.md#manual-homing-and-mug-playback), wait
     for **Mug reference saved**, then close Motor controls without enabling.
     Use the same computer, host and CAN interface.
   - For manual control, check the hand and wrist before choosing **Enable
     motion**. First activation after a hand reboot may move the servos.

The boot travel cap still clips the usable range. An elbow at raw +3° with
a taught range of 0° to 6° now accepts raw CAN targets from +3° to −3°
because the elbow direction is inverted. The ESP32 counters stay unchanged.
The thumbs-up demo and standalone twin slider use the firmware boot
reference. The saved 3D preview uses the recorded arm calibration offsets.

Orin rejects other motion commands during homing. It expires hold replies,
monitors feedback and requests a stop on loss of control. STEP counts can
miss physical errors. A STOP reply does not verify physical standstill.
Software cannot guarantee stopping distance or replace the independent
cutoff. If movement continues, use the cutoff. Validate direction, release,
focus loss, travel, STOP and loss of connection in a supervised bench test
before relying on the procedure.

## Review the last joint positions

Open **Joint memory…** in Motor controls or Camera arm twin. On the connected
desktop the left column shows the previous run for the same SSH host and CAN
interface. The right column shows incoming reports. In preview mode choose a
saved file from `.aurora/joint-memory/` on the same PC. The filename is a hash
of the host and interface. The file contains no SSH password.

The four stepper rows show signed STEP counts, steps per degree in the saved
file, and operator degrees from the controller boot reference. With older
reports the row shows the CAN angle alone. The six hand rows show commanded
PWM and its logical angle. The desktop records unselected joints too.
Mug playback checks all four stepper counts, even for a partial plan.
Passive reports cannot enable a board or complete a move.

| State | Meaning |
|---|---|
| Unknown | Startup, interruption, expired feedback or lost reference. Check the physical marks before enabling. |
| Verified | The operator confirmed the physical reference. No controller has measured the pose. |
| Estimated | The output has changed or a move has been requested. Steps can be missed and a servo can stall. |

After physical confirmation the desktop saves changed reports in the
background, normally up to four times a second and also at motion boundaries
and shutdown. It replaces the JSON file atomically. An unexpected power loss
can leave the previous checkpoint. A clean exit describes the software
session only. Check each row's time. Amber rows are from an older session.
An interrupted run may show a partial move. Reconnecting and observing boot
zeroes alone leaves the saved run intact.

Each restart begins at **Unknown**. Check fixed and moving marks on every
joint against the calibrated, supported reference. If the marks disagree,
leave motion disabled and restore the reference using the lab procedure.
Never use **Set current pose as 0°** to hide an offset. Only confirm when
the physical reference is correct. The desktop never sends historical values
as targets, seeds the ESP32 counters, or restores motion permission. The
hand's existing first-enable behaviour still applies.

**Simulate saved pose…** renders a read-only front and side view using the
[calibrated joint map](arm-twin.md#physical-control). It requires a report
for every joint from one session and angles within the model's range.
Finger curl is an illustration of each commanded output. Inspect individual
rows when a combined preview is unavailable.

**Joint caps…** sets a separate speed cap for each manual arm joint in the
current session. The lower of the global and individual caps applies.
Existing servo limits and the firmware acceleration ramps remain active.
Held control inserts an intermediate hold before a change of direction and
requires another acknowledged input. Releasing the control still requests
STOP. The manual panel records the working zero, calibration reference,
taught ranges and individual caps for review. The separate taught limits
file remains the source of travel limits.

### Future encoder integration

The current arm uses open-loop control. For a future independent encoder
adapter, convert calibrated sensor readings to operator degrees relative
to the same boot reference first. Supply a separate desktop event of this form.

```json
{"event":"encoder_sample","axis":"elbow","degrees":12.3,"age_s":0.02,"valid":true,"calibrated":true}
```

`JointMemory.observe_encoder` also accepts a host monotonic sample time
directly. The viewer compares fresh readings within 200 ms of a step
estimate. It reports encoder minus estimate. Missing, invalid or expired
readings provide no position authority. The ordinary CAN angle and STEP
reports never enter this sensor path. The current Orin adapter emits no
encoder events. Selecting the hardware, calibrating sign, offset and gearing,
checking timestamps, and validating closed-loop control remain future work.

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

For a new calibration, align the stationary arm with the physical marks
and select **Set current pose as 0°**. Every enabled joint needs fresh
feedback. The first zero establishes the arm limit reference. Later changes
to the working zero leave that reference fixed. After [manual homing](#manual-homing)
both arm references are already set.

The wrist uses signed degree targets relative to its working zero. Choose
a point between its endpoints if you need both directions.

Open **Teach limits**, select the joint, enter **Min °** and **Max °**, and
click **Save entered limits**. Use **Confirm arm reference** only when the arm is at that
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
or manual movement. The configured arm travel cap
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
