# Robot elbow node

This program controls the elbow stepper motor and supports optional upper-arm IMU telemetry.
The RMT-based open-loop motor implementation comes from
`Oskar_Lind_ESP32_Shoulder_motor_control` and is configured for the encoder-free
`christian-demo` sequence.

## Steps for building and flashing the program

The demo build uses PlatformIO:

```powershell
pio run
pio run -t upload --upload-port COMx
```

Replace `COMx` with the elbow board's port. Building alone does not flash the
board. The equivalent ESP-IDF steps are:

The steps for building and flashing the ESP32-C3-Zero with the program are as follows:
```sh
idf.py set-target esp32c3
idf.py menuconfig # In case you need to configure some settings.
idf.py build flash # Build and then flash the ESP32-C3-Zero connected to the computer.
```

Once you've set the target and set your configuration in menuconfig, you can just run the last command
from then on.

## Monitoring the program

If you are connected to the ESP-C3-Zero from a computer via its USB-C
port, you can monitor its output to see if things are working as they
should by running:

```sh
idf.py monitor
```

## Configuration

The program has LIMB specific settings that can be configured using `idf.py menuconfig`.

### Elbow encoder feedback

Elbow V3.0 receives encoder counts from shoulder as an SPI slave on `SPI2_HOST`.
The SPI connector J6 maps SCLK to pin 4 (GPIO2), CS to pin 3 (GPIO3) and MOSI to
pin 2 (GPIO4). J6 pin 1 (GPIO5 / MISO) is unused by the one-way link. J1 pin 1
provides a ground connection. The
[shoulder module README](../robot_shoulder_module/readme.md#elbow-encoder-feedback)
describes the shared bus, the wiring from shoulder J8 and the frame format.

Motor startup requires assigned SPI pins, measured encoder calibration in
`s_elbow_stepper_cfg.encoder`, and a fresh, valid frame. The motor uses encoder degrees
for feedback. It latches a stop when the most recent valid frame reaches 50 ms old, checked
on the 10 ms motor cycle. New feedback resumes CAN joint-angle reporting after a timeout.
A restart is required to rearm the motor after feedback loss. CAN retains the existing
actuation, stop and joint-angle status messages.

### Open-loop CAN control

`kEnableOpenLoopControl` is set to `true` for `christian-demo`. This mode uses
the existing CAN connection and starts without the shoulder SPI link or an
absolute encoder. The physical pose at boot is treated as `0` degrees. The
firmware accepts targets from -10 to +10 degrees and at most 1 degree per
second. Confirm that there is safe travel in both directions and that the
configured 15:1 reduction and 1/32 microstepping match the hardware.

- `0x240` takes the usual two little-endian floats, the absolute joint target
  in degrees followed by speed in degrees per second. Use positive speed up to
  1 degree per second in both directions. Invalid values are rejected before
  they reach the RMT motor controller.
- `0x140` latches STOP until reboot and echoes an optional four-byte token on
  `0x3A3`. The in-flight burst can finish, which
  takes up to about 9 ms of pulse output. The elbow board can retain holding
  torque after STOP because its driver enable is wired in hardware.
  Return to the configured reference pose before rebooting.
- `0x4A0` reports the estimated joint angle in the usual format. The ESP32-C3
  counts steps from completed RMT bursts. Missed steps or a stall can make
  this estimate differ from the physical angle.

### Force reenabling CAN when entering a Bus Off state
The program can be configured to automatically reenable the CAN bus in case a Bus Off state occurs
by running `idf.py menuconfig` and checking `LIMB config -> Force reenable CAN on bus off`.
The CAN bus is noisy enough that this module risks entering a Bus Off state regularly, so
it's probably a good idea to check it.

> [!warning]
> The Bus Off state happens for a reason, so be careful if you force reenable the bus.
> Read the [CAN driver components readme] for more information.

### Optional IMU

The elbow V3.0 schematic has no dedicated I2C connection for an IMU. IMU telemetry
is disabled by default. For an externally wired IMU, set `IMU_SDA_PIN` and
`IMU_SCL_PIN` in [main.c](main/main.c) to the free GPIOs used for that wiring, then enable
`LIMB config -> Enable IMU` in `idf.py menuconfig`.

## Stepper motor

The stepper motor is a [Joy-IT NEMA17-04](https://joy-it.net/en/products/NEMA17-04)
controlled using a [Pololu DRV8825 stepper motor driver](https://www.pololu.com/product/2133).
The stepper driver is current limited to 1 A by setting the reference voltage to
0.5 V using the process explained on its [product
page](https://www.pololu.com/product/2133).

## Motor joint and speed limits in CAN actuation messages

The CAN handler rejects non-finite values, non-positive speed, targets outside
-10 to +10 degrees and speed above 1 degree per second. The RMT controller also
clamps its internal target to the configured open-loop limits.

## CAN messages

The elbow V3.0 CAN transceiver connector J5 uses TX on pin 1 (GPIO1) and RX on
pin 2 (GPIO0).

The program receives CAN messages with a recipient ID of `CAN_RECIPIENT_ROBOT_ELBOW`:

| CAN message name                       | CAN ID |
| --                                     | --     |
| `CAN_ID_ROBOT_ELBOW_UP_DOWN_ACTUATION` | 0x240 |
| `CAN_ID_ROBOT_ELBOW_UP_DOWN_STOP`      | 0x140 |

Furthermore, it sends the CAN messages:

| CAN message name                           | CAN ID |
| --                                         | --     |
| `CAN_ID_ROBOT_ELBOW_UP_DOWN_POTENTIOMETER` | 0x4A0  |
| `CAN_ID_ROBOT_ELBOW_UP_DOWN_STOP_ACK`       | 0x3A3  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_GYRO_PITCH`    | 0x5A0  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_GYRO_ROLL`     | 0x5A1  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_GYRO_YAW`      | 0x5A2  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_ACCEL_X`       | 0x5A3  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_ACCEL_Y`       | 0x5A4  |
| `CAN_ID_ROBOT_UPPER_ARM_IMU_ACCEL_Z`       | 0x5A5  |

## Location of the module on the arm

The module is located behind the front plate, as shown in the image:

![Image of the robot arm with the elbow module located inside its front plate](/res/elbow_module.jpg)

## PCB details

The files for the PCB of the module are located in the [`/designs/KiCad/LIMB_Biceps/`](/designs/KiCad/LIMB_Biceps/) directory.
