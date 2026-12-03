# Run the physical LIMB arm

The Control Center runs on the PC. A private Ethernet link connects the PC to
Orin. Orin sends CAN frames through its transceiver to the ESP32 controllers for
the shoulder, elbow, and hand/wrist. The sensor kit and camera connect to the PC
for recording and simulation. The shoulder controller can read the SPI encoders
and forward elbow feedback in its encoder mode.

## Copy the offline kit to Orin

In **Robot**, enter the Orin SSH host and password or use an SSH key. With the
live panel closed, click **Install offline kit on Orin** to copy and verify
the current kit directly over the local connection.

For manual file transfer:

1. On the PC, open **Robot → Export offline Orin kit**. Copy
   `AURORA-Orin-Offline.zip` by USB or over the local link.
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
   SSH host field, including your Orin username. The password lasts for the current
   Control Center session. Leave it blank if your desktop SSH key is already
   authorized. If the
   server is unavailable, the status and elbow tools can still run from the
   Orin terminal. Prepare the SSH server from the local system image or
   offline packages before using the desktop link.
3. In **Robot**, enter the same SSH address or alias and the CAN interface.
   Click **Check CAN status**. Look in **Activity** for the
   state, bitrate and error counters. This check reads Orin's interface
   without sending CAN frames.

If the interface needs restarting, close the motor panel, physically disconnect
motor power, then choose **Robot → Restart CAN**. The account on Orin needs
permission to bring the interface down and back up with `sudo ip`. The app uses
the current password if you entered one. SSH key login with a blank password
requires passwordless permission for those commands. Activity shows the DOWN
and UP confirmations and the Linux transmit queue before and after the restart.
An empty Linux queue means zero outstanding packets in the queue reported by
`tc`. The CAN controller's `berr-counter` and cumulative error totals are
separate readings that may persist across a down/up. Check that the bus remains
ERROR-ACTIVE and that the error counters stay steady before restoring motor power.

## Flash the right ESP32 from the PC

Disconnect motor power. Plug in one ESP32 over USB, select its project and serial
port under **Robot → ESP32 firmware**, then choose **Build**, **Flash**, and
**Serial monitor** as needed. Prepare ESP-IDF on the PC before going offline.

| What you are doing | Project |
| --- | --- |
| Verify the elbow CAN round trip with STEP held idle | `elbow_can_test` |
| Test an unloaded elbow with angle estimated from motor steps | `elbow_open_loop_test` |
| Use the calibrated elbow controller with feedback from shoulder | `robot_elbow_module` |
| Use the shoulder ESP32 for its three steppers | `robot_shoulder_module` |
| Use the hand/wrist ESP32 with the servo hardware | `robot_hand_motor_module` |

Use the [robot firmware guide](../firmware/robot/README.md) to check each target,
build profile, and calibration requirement. In particular, in the tracked
shoulder open-loop profile the angles are estimated, and elbow SPI feedback is
unavailable. The calibrated elbow profile requires the measured calibration for
the installed assembly.

## Check one controller at a time

Use **Check CAN feedback** to listen for three seconds. Activity shows the CAN
ID and frame count for each enabled shoulder and elbow axis, plus the change in
bus error counters. The current bench setup leaves shoulder left/right disabled.

1. With `elbow_can_test` flashed and the joint disconnected from motor power,
   run **Check elbow CAN**. Look for matching replies and unchanged error
   counters in Activity. If no reply appears, check the firmware, both
   transceivers, common ground, CANH/CANL and termination with power off.
2. Use **Practise bench controls** on the PC or open **Open live CAN panel**
   to connect to Orin and listen for shoulder and elbow angles. Use the
   encoder-free shoulder and elbow bench firmware, an unloaded and supported
   arm, and a physical power cutoff.
3. With the arm stationary in the pose you choose, click **Set current pose
   as 0°**. This sets a panel reference for the axes with fresh feedback.
   The ESP32s estimate movement from their boot pose, and the panel sends
   no motor command when setting zero. Set zero again after restarting an
   ESP32 or reopening the panel.
4. Jog with **−** and **+**, enter an angle and press **Enter**, or click
   **Send entered targets** to send all filled rows. Each entered target
   must be within 5° of the latest estimate and within ±10° of the original
   ESP32 boot angle. Speed is limited to 1°/s.
5. Check that the joint stopped after **Stop**. **Esc** requests **Stop all**.
   If the connection drops or the
   joint fails to stop, use the physical cutoff. Orin attempts to send STOP
   when the desktop goes away or feedback becomes stale. Confirmation is
   at the joint. A working CAN path is required for STOP to reach the ESP32.

The desktop bench panel covers shoulder and elbow. The hand/wrist firmware is
available to build, flash and monitor. Live sensors, recording replay and DMP
playback drive the desktop simulation.
