# Robot firmware

Open **Robot → Show setup and diagnostics** to select a project, build, flash or monitor.
For flashing, plug the ESP32 into this PC by USB and select its COM port.
Use **Build** to prepare the firmware, then **Flash** to upload it.

| Project | ESP-IDF target | Function |
| --- | --- | --- |
| `robot_shoulder_module` | `esp32` | Three steppers in encoder-free CAN mode |
| `robot_elbow_module` | `esp32c3` | Encoder-free elbow stepper with CAN feedback from counted steps |
| `robot_hand_motor_module` | `esp32c3` | Hand and wrist servos |
| `elbow_open_loop_test` | `esp32c3` | Encoder-free CAN motor test using completed RMT bursts to estimate the angle |
| `elbow_can_test` | `esp32c3` | CAN request and reply with STEP held idle |
| `robot_shoulder_module/test` | `esp32` | Standalone [shoulder pulse test](robot_shoulder_module/test/README.md) |
| `robot_elbow_module/test` | `esp32c3` | Standalone [elbow pulse test](robot_elbow_module/test/README.md) |

The GUI uses ESP-IDF directly when available, or PlatformIO with the ESP-IDF
version pinned in each project. Build each board type on the PC once while it
has internet access to cache its toolchain. Orin can stay offline.
Disconnect motor power when connecting a debugger or flashing a board.

The elbow firmware defaults to open-loop CAN. Set the travel and speed in the
live panel for the assembled arm. If you enable SPI encoder mode, fill in the measured encoder
calibration for the installed mechanism before attempting movement.
The shoulder firmware defaults to open-loop CAN. It reports an estimated
angle from STEP pulses. Choose `robot_elbow_module` for the installed elbow board.
Both standalone pulse tests boot idle with the tracked configuration.

Use **Robot** on the PC for firmware and bench checks. The [Orin guide](../../docs/orin.md)
covers the offline CAN kit and the local connection. Use **Elbow echo test (test firmware)**
with `elbow_can_test`. **Open AURORA motor panel** uses estimated angles and
enables axes as their feedback arrives. **Set current pose as 0°** is optional.
Confirm STOP at the joint, with a physical power cutoff within reach.

The shoulder, elbow and hand boot with motion disabled. The live motor panel
and demo establish a fresh CAN session with **Enable motion**. The first hand
enable applies its configured startup pose. A bus-off or expired session stops
the current move without replaying it on reconnect.

The open-loop shoulder and elbow projects echo four-byte STOP tokens. The
elbow can finish a STEP burst already in flight. Its next fresh target can
start motion after a clean STOP. A STEP transmitter failure still requires
restoring the reference and restarting the board. The hand project accepts a STOP for the wrist,
each finger, or all fingers. With `AURORA_HAND_DEMO_HOME` enabled, the hand
and wrist initialize at their configured logical minima. Verify what that
means on the assembled hand before powering its motors.
