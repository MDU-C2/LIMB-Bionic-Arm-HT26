# Standalone elbow motor test

Build and flash this ESP32-C3 project from `robot_elbow_module/test` in an ESP-IDF
terminal.

```powershell
idf.py build
idf.py -p COM5 flash monitor --no-reset
```

Replace `COM5` with the elbow board's port. Flashing boots the test and starts
one move. `--no-reset` keeps the monitor from rebooting the board and starting
another move. The VS Code workspace enables the same monitor setting.

This test only needs the elbow board and powered stepper driver. It sends STEP on
GPIO7 and DIR on GPIO6. The driver's enable and microstepping are set in hardware.

Edit [main/main.c](main/main.c) to set the test angle.

- `kStartingAngleDeg` assigns an angle to the physical boot pose. Use `0.0f` to
  call that pose zero.
- `kTargetAngleDeg` is the commanded joint angle. Both angles default to zero,
  so the motor stays still. From a starting angle of zero, try `0.1f` or `-0.1f`
  at the default speed of 0.5 degrees per second. The test rejects moves over
  2 degrees.
- `kReverseDirection` flips which way a positive angle moves the joint.

Confirm the configured 15:1 reduction and 1/32 microstepping match the hardware
before moving the assembled elbow. Support the arm, keep clear of the joint and
start away from its mechanical stops.

Rebuild and flash after changing the target. Each boot sends one move after a
one-second delay. Return the joint to the chosen starting pose before rebooting.
The monitor reports the angle estimated from the transmitted pulses. A stall or
missed step can make the actual elbow angle differ.
