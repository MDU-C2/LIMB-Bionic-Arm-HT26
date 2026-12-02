# LIMB – Bionic Arm

Projekt för DVA490/DVA474 vid Mälardalens universitet.

## Christian demo

Den här branchen innehåller den isolerade demon där axeln lyfts och handen
gör tummen upp. Börja med [motor_test/README.md](motor_test/README.md) och
följ checklistan innan motorström kopplas in.

Demon består av:

- `robot_shoulder_module`: encoderfri styrning av axelns tre motorer.
- `robot_elbow_module`: encoderfri elbow/bicep-styrning med STOPP-kvitto.
- `robot_hand_motor_module`: handens ESP32-C3-firmware med validerade CAN-kommandon.
- `motor_test/thumbs_up_demo.py`: förhandsvisning, separata tester och hela
  motorsekvensen före tummen upp.

Axelkoden är hämtad från `majd-deadreckoning-motor-control`, elbow använder
Oskar Linds RMT-baserade open-loop-styrning från
`Oskar_Lind_ESP32_Shoulder_motor_control`, och handens kalibrering och koppling
är hämtade från `Jonas-AURORA`. All integration och alla demoändringar ligger i
`christian-demo`.
