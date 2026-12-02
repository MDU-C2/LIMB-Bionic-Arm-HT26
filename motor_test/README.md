# Tummen upp-demo – körordning

Demon gör följande:

1. Öppnar handen.
2. Flyttar endast axeln `updown` långsamt till ett absolut mål från bootläget.
3. Delar automatiskt en rörelse på 10° i två kommandon: 5° och 10°.
4. Skickar STOPP till axeln och väntar på ett matchande kvitto på `0x3A0`.
5. Stänger index-, lång-, ring- och lillfinger medan tummen lämnas öppen.

Axelns vinkel på `0x4A2` är en open-loop-uppskattning från stegpulser, inte en
fysisk mätning. Om armen kärvar kan programmet därför inte upptäcka den
verkliga avvikelsen. Ha alltid ett oberoende fysiskt nödstopp.

## Informationen ni måste kontrollera på hårdvaran

Kontrollera detta innan live-läge:

- Att axelkortet verkligen är ESP32-kortet med STEP GPIO 19, DIR GPIO 18,
  CAN TX GPIO 1 och CAN RX GPIO 3.
- Att handkortet är ESP32-C3 med CAN TX GPIO 6 och CAN RX GPIO 10.
- Vilket tecken som lyfter armen: `+1°` eller `-1°`. Anta inte riktningen.
- Att bootläget är ett säkert mekaniskt nolläge med minst 10° fri rörelse i
  vald riktning.
- Att handens fem servon är kopplade till GPIO 0–4 och att 0° verkligen är
  öppen position. Kontrollera fingrarna utan last.
- Att `can0` kör 1 Mbit/s, har terminering och tar emot färska `0x4A2`-ramar.
- Att en person står vid den fysiska strömbrytaren under hela provet.

Kör inte denna encoderfria demo med armen monterad på en person.

## 1. Bygg – detta flashar ingenting

Från repots rot:

```powershell
cd robot_shoulder_module
pio run
cd ..\robot_hand_motor_module
pio run
```

Färdiga filer:

- `robot_shoulder_module/.pio/build/shoulder_esp32/firmware.bin`
- `robot_hand_motor_module/.pio/build/hand_esp32c3/firmware.bin`

Ladda bara upp till rätt kort och byt `COMx` mot kortets port:

```powershell
pio run -t upload --upload-port COMx
```

Handen går till logisk minposition/öppen hand när handkortet startar. Håll
mekanismen fri vid inkoppling och reset.

## 2. Förhandsvisa utan CAN

På datorn/Orin:

```sh
cd motor_test
python3 thumbs_up_demo.py
```

Tryck `STARTA TUMMEN UPP`. Loggen visar alla ramar men skickar ingenting.

## 3. Kontrollera axelriktningen med 1°

Använd det manuella verktyget först:

```sh
python3 motor_control.py --live --verified updown
```

Välj endast `Shoulder up/down`, sätt hastighet `0.5` och mål `+1`. Om armen
går nedåt, stoppa och prova `-1`. Skriv ned vilket tecken som lyfter. Kontrollera
att loggen visar `STOP confirmed` när ni stoppar.

## 4. Kontrollera handen separat

```sh
python3 thumbs_up_demo.py --live --verified hand
```

Använd först `ÖPPNA HAND`, sedan `TESTA TUMMEN UPP`. De knapparna rör inte
axeln. Avbryt direkt om ett finger går åt fel håll eller når ett mekaniskt stopp.

## 5. Kör hela demon

Om positiv riktning lyfter:

```sh
python3 thumbs_up_demo.py --live --verified updown hand --up-target 10 --speed 1
```

Om negativ riktning lyfter, använd `--up-target -10`. Programmet vägrar mål
utanför ±10°, hastighet över 1°/s, delsteg över 5°, gammal återkoppling och
saknat STOPP-kvitto.

`STOPP ALLT` skickar STOPP till axel, fingrar och handled. Om CAN eller
programmet slutar svara ska ni använda den fysiska strömbrytaren.

## CAN som används

| Funktion | CAN-ID | Payload |
| --- | ---: | --- |
| Axel up/down | `0x220` | `<ff`: mål, hastighet |
| Axel STOPP | `0x120` | 4-byte slump-token |
| Axel STOPP-kvitto | `0x3A0` | Samma token |
| Axel uppskattad vinkel | `0x4A2` | `<f` |
| Tumme/index/lång/ring/lillfinger | `0x261`–`0x265` | `<ff`: mål, hastighet |
| Alla fingrar STOPP | `0x161` | Tom payload |

Alla flyttal är little-endian 32-bitars IEEE-754 och CAN-hastigheten är
1 Mbit/s.
