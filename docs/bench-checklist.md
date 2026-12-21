# Physical arm checklist

Use this alongside the lab procedure and [Orin guide](orin.md). Start with **Robot → Practise bench controls** for an offline rehearsal. Keep motion disabled whenever the reference, wiring, support or clearances are uncertain.

## Identify the setup

- [ ] Record the arm revision, controller labels, firmware build/profile, software commit and operator. Check the [board projects](../firmware/robot/README.md) and [motor settings](motor-settings.md) against the installed assembly. Follow the lab procedure for isolation and support before wiring or flashing.
- [ ] Identify the PC → private Ethernet/SSH → Orin → CAN transceiver → ESP32 path. Camera USB and wearable BLE terminate at the PC. Confirm the local host, interface and matching [offline kit](orin.md#copy-the-offline-kit-to-orin).
- [ ] With motor power disconnected, follow [connection checks](orin.md#connect-the-pc-locally). **Check CAN status** reads the interface. **Check CAN feedback** verifies returning frames. Record bitrate, error counters, expected IDs and missing replies. A transmit confirmation alone cannot verify controller response.
- [ ] Check the independent cutoff, support and stop behaviour under the lab's supervised procedure. Keep the work area clear. Resolve unexpected motion, lost feedback, missing STOP replies or driver faults before continuing.

## Restore the same reference

- [ ] Confirm the installed shoulder and elbow profiles report signed step counts, motion sessions and STOP replies. Identify all four physical mark pairs and the pose used to teach limits. If no verified marks exist, arrange initial calibration with the lab lead.
- [ ] Follow [Manual homing](orin.md#manual-homing) with the arm supported and unloaded. Check boot travel and speed caps. Previously taught limits cannot protect an unreferenced arm. Verify each direction and the clear path before jogging one joint at a time.
- [ ] At rest, check all four mark pairs, then **Confirm arm reference**. This sets the working zero and limit reference together. Review [taught limits](orin.md#teach-travel-limits), including any **Not taught** row. Verify wrist and finger PWM endpoints separately. Manual homing leaves these channels disabled.
- [ ] Treat saved angles as estimates. Record any mark mismatch before re-homing. A restart, suspected slip or lost reference calls for another physical check. Step counts cannot reveal every missed step.

## Before a cup trial

- [ ] Measure both table heights, the gap **between tables**, shoulder-to-rear-edge distance, marker centres, cup diameter, height and mass. Record units and viewing direction. Use [the scene description](mug-pickup.md#run-the-simulated-transfer) to identify estimated dimensions.
- [ ] Review the independently taught nine-stage plan in operator degrees and check it unloaded under supervision. Keep the camera and pickup zone fixed. Verify the detection gate in preview. The V11 path uses different ranges and cannot be sent directly to the motors.
- [ ] For a manually referenced run, wait for **Mug reference saved**, close Motor controls while disabled and keep the controllers powered and stationary. Check the same PC, host, channel and **manual home** prompt. If the prompt shows **firmware boot**, stop and resolve the reference. Follow the [playback procedure](mug-pickup.md#manual-homing-and-mug-playback) including when to repeat homing.
- [ ] Save each attempt, including stops and failed grasps, using the [trial record](validation.md#physical-trial-record). Leave the arm in the lab's supported shutdown state.
