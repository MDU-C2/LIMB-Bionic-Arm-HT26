# AURORA

AURORA is a student project at [Mälardalen University](https://www.mdu.se/) exploring how a bionic arm could support stroke rehabilitation. Building on [LIMB HT25](https://github.com/MDU-C2/LIMB-HT25), the HT26 team brought movement recording, simulation and physical arm control into one desktop application.

<p align="center">
  <img src="docs/aurora-arm.png" width="390" alt="The orange and black LIMB arm beside the cup on marker 2, with marker 3 to the left">
  <br>
  <em>The HT26 lab setup for moving a cup from marker 2 to marker 3.</em>
</p>

## Platforms used

An ESP32-C3-Zero sends muscle activity (EMG) and motion data from two IMUs to a PC over Bluetooth Low Energy. An OAK-D camera connects by USB. The PC runs the AURORA Control Center and the PyBullet simulator.

For physical control, the PC connects over a local network to an NVIDIA Jetson AGX Orin. The Orin exchanges CAN messages with the ESP32 controllers for the shoulder, elbow, wrist and hand. See the [system map](docs/architecture.md#system-map).

## Running the program

Run `Setup.bat` once with internet access, then use `Start.bat` to open AURORA offline. On macOS or Linux, use `Setup.command` and `Start.command`.

**[Start here](docs/start-here.md)** to try the cup transfer without hardware. In the Control Center, choose **Robot → Show demos → Simulator demos → Cup transfer (V11)**.

For keyboard or sensor control, open **Simulation**. Adjust the [two-table lab layout](docs/lab-layout.md) there.

To record a movement, check [electrode placement](docs/recording-guide.md#electrode-placement), then follow the [recording guide](docs/recording-guide.md#before-the-first-trial) for calibration and capture.

## Controlling the arm

Start with the [bench checklist](docs/bench-checklist.md) and [Orin connection guide](docs/orin.md). Check the [CAN wiring](Software/CAN/CAN.md) against the installed boards before connecting the arm.

The controllers estimate the four arm joint positions by counting commanded steps. After a restart, use [manual homing](docs/orin.md#manual-homing) to restore the physical reference for the taught limits. Physical cup transfer uses a [separately taught plan](docs/mug-pickup.md#physical-playback-after-calibration). The V11 demo runs in simulation only.

## Structure of the repository

- [`src/aurora/`](src/README.md) contains the desktop app, sensor processing, recording, simulation, learning and robot control.
- [`firmware/`](firmware/README.md) contains the ESP32 programs for the wearable and the arm.
- [`hardware/`](hardware/README.md) links to the board designs and tracks the status of the mechanical CAD.
- [`scripts/`](scripts/README.md) contains setup tools, device checks and the offline Orin kit.
- [`data/`](data/README.md) holds inherited recordings. New recordings and results stay local in `outputs/`.
- [`tests/`](tests/README.md) contains the software checks. See [local validation](docs/validation.md) to reproduce the simulation and sensor experiments.
- [`docs/`](docs/README.md) contains the operator guides, [development notes](docs/architecture.md) and [open work](docs/open-work.md).

## Contributors

- Majd Sheikh Mahmoud
- Christian Mokhtar
- Jonas Gerne
- Oskar Lind
- Cornelia Wahlman
- Antonia Sofia Juric
