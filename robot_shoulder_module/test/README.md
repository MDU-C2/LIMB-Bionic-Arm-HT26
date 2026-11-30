# Standalone shoulder motor test

This ESP-IDF project runs on the shoulder's ESP32-DevKitC V4 with the
ESP32-WROVER-IE. It sends a fixed number of STEP pulses and estimates the
resulting joint angle. The test requires neither CAN nor encoder feedback.

Edit [main/main.c](main/main.c) to configure one move.

- Set `kMotorToTest` to `kMotorUpDown`, `kMotorLeftRight`, or
  `kMotorUpperArmRotation`. The default `kMotorNone` sends no pulses.
- Set `kStartingAngleDeg` to the angle you assign to the physical boot pose.
  With a start of `0.0f`, set `kTargetAngleDeg` to `0.1f` or `-0.1f` for a small
  direction check. The default speed is 0.5 degrees per second. The test rejects
  moves greater than 2 degrees.

The pin assignments and gear ratios come from the shoulder firmware. Verify
the pin assignments, especially the up/down and left/right PCB wiring, and
check the driver microstepping is set to 1/32 before powering the motors.

| Selection | STEP GPIO | DIR GPIO | Configured reduction |
| --- | ---: | ---: | ---: |
| `kMotorUpDown` | 19 | 18 | 120:1 |
| `kMotorLeftRight` | 0 | 4 | 285:1 |
| `kMotorUpperArmRotation` | 15 | 2 | 15:1 |

The firmware only routes pulses to the selected STEP output. The driver enable
lines are set in hardware, so an unselected motor can still have holding torque.
For isolation during reset as well, power only the selected driver. GPIO0 and
GPIO15 are sampled at boot before this test can hold them low. [ESP32 GPIO documentation](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32/api-reference/peripherals/gpio.html)

With motor power disconnected, build and flash from `robot_shoulder_module/test`
in an ESP-IDF terminal. Replace `COM5` with the shoulder board's port.

```powershell
idf.py build
idf.py -p COM5 flash monitor
```

Support the arm and start clear of the mechanical stops. With the monitor
connected, restore motor power and reset the board when ready. A configured move
starts one second after initialization on each boot. Return the joint to the
chosen starting pose before repeating the test. The logged angle is an estimate
and can differ from the actual angle if the motor misses steps.
