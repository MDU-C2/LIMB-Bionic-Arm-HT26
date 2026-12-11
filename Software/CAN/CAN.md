# CAN communication and wiring – AURORA HT26

The Jetson AGX Orin and the four ESP32 modules share a CAN bus. This guide follows the physical wiring from the Orin end to the Hand end.

![CAN wiring overview showing the Orin, Shoulder, Elbow, Wrist and Hand, with 120 Ω termination at both ends](CAN_Schematic.png)

## CAN bus wiring

CAN-H and CAN-L form the differential pair. Connect CAN-H to CAN-H and CAN-L to CAN-L at each hop. The wire colours below are from the diagram.

| From | To | Yellow (CAN-H) | Green (CAN-L) |
|---|---|---|---|
| Orin transceiver | [Shoulder](../../PCB_Designs/Shoulder/Shoulder.kicad_pcb) | Orin transceiver J2 pin 2 ↔ Shoulder J6 pin 1 | Orin transceiver J2 pin 1 ↔ Shoulder J6 pin 2 |
| Shoulder | Elbow transceiver | Shoulder J6 pin 1 ↔ Elbow J2 pin 2 | Shoulder J6 pin 2 ↔ Elbow J2 pin 1 |
| Elbow transceiver | Wrist transceiver | Elbow J2 pin 2 ↔ Wrist J2 pin 2 | Elbow J2 pin 1 ↔ Wrist J2 pin 1 |
| Wrist transceiver | Hand transceiver | Wrist J2 pin 2 ↔ Hand J2 pin 2 | Wrist J2 pin 1 ↔ Hand J2 pin 1 |

J2 refers to the bus connector on each custom transceiver PCB. Shoulder uses its onboard transceiver and exposes CAN-H and CAN-L on J6. The table shows which pins share the bus. Check the installed harness for the exact splice locations where the pair continues to the next node.

| Node in bus order | 120 Ω across CAN-H and CAN-L |
|---|---|
| Jetson AGX Orin transceiver | Fitted (bus start) |
| Shoulder | Open |
| Elbow transceiver | Open |
| Wrist transceiver | Open |
| Hand transceiver | Fitted (bus end) |

Fit one **120 Ω** termination resistor across CAN-H and CAN-L at each physical end: the **Orin transceiver** and the **Hand transceiver**. Leave termination unpopulated at Shoulder, Elbow and Wrist. On the custom transceiver PCB, **R2** is the termination resistor. With the bus powered off and both ends connected, the resistance across CAN-H and CAN-L should be approximately 60 Ω.

## Custom CAN transceiver pinout

These connector pins are from the [custom transceiver PCB layout](../../PCB_Designs/CAN_Transceiver/CAN_Transceiver.kicad_pcb) and [schematic](../../PCB_Designs/CAN_Transceiver/CAN_Transceiver.kicad_sch). The pin numbers apply to this PCB design.

| Node | Blue · TX → D input | Orange · RX ← R output | Red · 3.3 V → J1 pin 4 | Black · GND ↔ J1 pin 3 |
|---|---|---|---|---|
| Jetson AGX Orin (CAN0) | Header pin 31 (`CAN0_DOUT`) → J1 pin 1 | Header pin 29 (`CAN0_DIN`) ← J1 pin 2 | Shoulder J7 pin 1 | Shoulder J7 pin 2 |
| [Elbow](../../PCB_Designs/Elbow/Elbow.kicad_pcb) | J5 pin 1 → J1 pin 1 | J5 pin 2 ← J1 pin 2 | J5 pin 3 | J5 pin 4 |
| [Wrist](../../PCB_Designs/Wrist/Wrist.kicad_pcb) | J14 pin 1 → J1 pin 1 | J14 pin 2 ← J1 pin 2 | J14 pin 4 | J14 pin 3 |
| [Hand](../../PCB_Designs/Hand/Hand.kicad_pcb) | J5 pin 1 → J1 pin 1 | J5 pin 2 ← J1 pin 2 | J5 pin 4 | J5 pin 3 |

J1 refers to the custom transceiver connector for the node in that row. **Elbow J5 has 3.3 V on pin 3 and GND on pin 4.** Wrist J14 and Hand J5 have GND on pin 3 and 3.3 V on pin 4. The Orin pin numbers refer to the 40-pin header on the AGX Orin Developer Kit. [NVIDIA CAN pinout](https://docs.nvidia.com/jetson/archives/r38.4/DeveloperGuide/HR/ControllerAreaNetworkCan.html)

The diagram shows the ESP32 boards fed by the 5 V step-down converter through the emergency-stop power path. The transceivers use **3.3 V** and share a ground reference with their controllers. The diagram shows the Orin-side transceiver taking 3.3 V and GND from the Shoulder side.
