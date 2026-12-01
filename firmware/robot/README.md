# Robot firmware

Open **Robot** to select a project, build, flash or monitor.
Use the serial port for the selected board. Use the same ESP-IDF environment
for build, flash and monitor.

| Project | ESP-IDF target | Function |
| --- | --- | --- |
| `robot_shoulder_module` | `esp32` | Three steppers in encoder-free CAN mode |
| `robot_elbow_module` | `esp32c3` | Elbow stepper and SPI feedback from shoulder |
| `robot_hand_motor_module` | `esp32c3` | Hand and wrist servos |
| `elbow_open_loop_test` | `esp32c3` | Encoder-free CAN motor test using an estimated angle |
| `elbow_can_test` | `esp32c3` | CAN request and reply with STEP held idle |
| `robot_shoulder_module/test` | `esp32` | Standalone [shoulder pulse test](robot_shoulder_module/test/README.md) |
| `robot_elbow_module/test` | `esp32c3` | Standalone [elbow pulse test](robot_elbow_module/test/README.md) |

Use ESP-IDF for robot builds. The wearable keeps its existing PlatformIO setup.
Disconnect motor power when connecting a debugger or flashing a board.

The elbow controller starts with calibration unset. Fill in the measured
encoder calibration for the installed mechanism before attempting movement.
The shoulder firmware defaults to open-loop CAN. It reports an estimated
angle from STEP pulses. For an encoder-free elbow use `elbow_open_loop_test`.
Both standalone pulse tests boot idle with the tracked configuration.

Use **Robot** on the PC for firmware and bench checks. The [Orin guide](../../docs/orin.md)
covers the offline CAN kit and the local connection. Use **Check elbow CAN**
with `elbow_can_test`. **Open live CAN panel** uses estimated angles and
enables the axes that report feedback after **Set current pose as 0°**.
Confirm STOP at the joint, with a physical power cutoff within reach.
