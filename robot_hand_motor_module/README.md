# Robot hand motor module (demo)

ESP32-C3 firmware for the demo hand. It was brought into `christian-demo`
from the latest hand implementation on `Jonas-AURORA`, then narrowed to CAN
servo control and hardened with CAN filtering, range checks and STOP handling.

## Wiring and protocol

- CAN: 1 Mbit/s, TX GPIO 6, RX GPIO 10
- Servo GPIO: thumb 0, index 1, middle 2, ring 3, pinky 4, wrist 5
- Actuation IDs: wrist `0x260`, thumb `0x261`, index `0x262`, middle
  `0x263`, ring `0x264`, pinky `0x265`
- Payload: two little-endian 32-bit floats: angle in degrees and speed in
  degrees/second
- Finger STOP: `0x161`; individual STOP IDs: `0x160` and `0x162`-`0x166`

At startup the firmware commands the logical minimum position, which is the
open-hand pose for the current reverse-servo calibration. Keep the mechanism
clear whenever the controller is powered or reset.

## Build/upload

```powershell
cd robot_hand_motor_module
pio run
pio run -t upload --upload-port COMx
```

Do the first powered test with the hand unloaded and access to a physical
power cut-off. Verify each finger at low speed before using the combined demo.
