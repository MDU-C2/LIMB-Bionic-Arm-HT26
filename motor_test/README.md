# AURORA – demo utan shoulder leftright

Programmen i `christian-demo` använder bara firmwaren i denna branch.
Shoulder `leftright` är utesluten ur tummen upp-demon eftersom riktningen
fortfarande behöver felsökas. Den äldre bilden `demo_sequence.png` visar
den tidigare sekvensen och gäller inte denna demo.

## Vad demon gör

Programmet kör bara en armmotor i taget:

1. Öppnar handen.
2. Lyfter axeln `updown` till standardmålet `+10°`, uppdelat i `+5°` och
   `+10°`.
3. Roterar överarmen till `+3°` och tillbaka till `0°`.
4. Böjer elbow/bicep till `+5°`.
5. Kör wrist till `3°` och tillbaka till `0°` med beräknad väntetid.
6. Gör tummen upp.

De tre aktiva stegmotorerna kör utan fysiska encoders. Vinkelramarna på CAN är
endast uppskattningar från skickade stegpulser. Om en motor kärvar vet
programmet alltså inte armens verkliga position.

Varje stegmotor måste ge STOPP-kvitto innan sekvensen fortsätter. Wrist och
fingrar saknar både vinkelstatus och STOPP-kvitto i handfirmwaren. Wrist-
rörelsen är tidsstyrd och innebär ingen bekräftelse av fysisk position.

## Hårda säkerhetsgränser

- Stegmotorer: `-10°` till `+10°` från kortets bootläge.
- Stegmotorer: högst `5°` per delkommando och `1°/s`.
- Wrist i demon: `0°` till `10°`, högst `1°/s`.
- En armmotor rör sig åt gången.
- Färsk open-loop-status krävs från `updown`, `upper` och `elbow` före start.
- Ingen status eller verifiering krävs från `leftright`.
- Saknad status, timeout eller saknat STOPP-kvitto avbryter hela demon.

Kör inte denna firmware med armen monterad på en person. Ha en fysisk
strömavstängning som inte är beroende av CAN eller Python-programmet.

## Information ni måste kontrollera

Innan full demo måste ni veta:

- Vilket tecken, `+` eller `-`, som ger önskad riktning för var och en av de
  tre aktiva armmotorerna.
- Att varje bootläge är ett säkert mekaniskt nolläge med minst 10° fri rörelse.
- Att STEP/DIR-pinnarna stämmer med era kort.
- Att handen öppnar/stänger åt rätt håll utan att servona når mekaniskt stopp.
- Att alla tre styrkort syns på samma terminerade CAN-buss vid 1 Mbit/s.

GPIO i den importerade testfirmwaren:

| Motor/kort | STEP | DIR | CAN TX | CAN RX |
| --- | ---: | ---: | ---: | ---: |
| Axel up/down | GPIO 19 | GPIO 18 | GPIO 1 | GPIO 3 |
| Axel left/right | GPIO 0 | GPIO 4 | GPIO 1 | GPIO 3 |
| Överarmsrotation | GPIO 15 | GPIO 2 | GPIO 1 | GPIO 3 |
| Elbow ESP32-C3 | GPIO 7 | GPIO 6 | GPIO 1 | GPIO 0 |

Handkortet är ESP32-C3: CAN TX GPIO 6, CAN RX GPIO 10, finger-servo GPIO
0–4 och wrist GPIO 5. Vid omstart kör handkortet alla servon till logiskt
`0°`. Starta demon från detta läge; flytta inte wrist med testpanelen mellan
handkortets omstart och demostart.

## 1. Bygg – detta flashar ingenting

```powershell
cd robot_shoulder_module
pio run
cd ..\robot_elbow_module
pio run
cd ..\robot_hand_motor_module
pio run
```

Firmwarefiler:

- `robot_shoulder_module/.pio/build/shoulder_esp32/firmware.bin`
- `robot_elbow_module/.pio/build/elbow_esp32c3/firmware.bin`
- `robot_hand_motor_module/.pio/build/hand_esp32c3/firmware.bin`

Flasha endast till matchande kort och byt `COMx` mot rätt port:

```powershell
pio run -t upload --upload-port COMx
```

Varje reset sätter nuvarande fysiska position till programmets `0°`. Placera
därför samtliga leder i säkra mittlägen innan korten startas om.

## 2. Förhandsvisa utan CAN

```sh
cd motor_test
python3 thumbs_up_demo.py
```

Tryck `STARTA HELA DEMON`. Loggen visar ordning, mål och CAN-ramar utan att
skicka någonting.

Kopiera de uppdaterade programmen till Orin från repots rot i PowerShell:

```powershell
scp .\motor_test\motor_control.py .\motor_test\thumbs_up_demo.py bigboyorin@192.168.55.1:~/
```

På Orin kan ni använda den befintliga Python-miljön
`~/LIMB-HT25/src/.venv/bin/python` i stället för `python3`.

## 3. Verifiera varje motor med endast 1°

```sh
python3 motor_control.py --live --verified updown upper elbow
```

Välj endast en motor åt gången. Använd hastighet `0.5` och mål `+1`. Tryck
STOPP och kontrollera STOPP-kvittot. Shoulder-motorerna kan sedan provas med
`-1`. Oskars RMT-styrning för elbow låser däremot STOPP fram till omstart:
bryt motorströmmen, för tillbaka leden till referensläget, starta om elbow-
kortet och starta om testpanelen innan ni provar `-1`. Panelen blockerar
ytterligare elbow-kommandon efter STOPP. Skriv ned vilket tecken som ger
önskad riktning för varje motor. Fortsätt inte om någon riktning, GPIO eller
STOPP-bekräftelse är fel.

## 4. Testa wrist och fingrar i Motor Control

```sh
python3 motor_control.py --live --verified wrist hand
```

`hand` gör alla fem fingrar valbara. Det går också att välja enskilda axlar,
till exempel `--verified wrist thumb index`. Välj en motor i panelen och
börja med ett litet mål. `0°` är öppen hand enligt nuvarande kalibrering.
Servoraderna visar `No feedback`; de kräver inga vinkelramar från CAN.

För att ha alla demots motorer valbara i samma panel:

```sh
python3 motor_control.py --live --verified updown upper elbow wrist hand
```

| Servo | Logiskt vinkelområde | Maxhastighet |
| --- | --- | --- |
| Wrist | 0–140° | 100°/s |
| Tumme | 0–30° | 40°/s |
| Pekfinger | 0–85° | 40°/s |
| Långfinger | 0–90° | 40°/s |
| Ringfinger | 0–50° | 40°/s |
| Lillfinger | 0–90° | 120°/s |

Panelen startar servohastigheten på `25°/s` och skickar automatiskt STOPP
efter sju sekunder. Långsammare/längre rörelser kan därför stoppas före målet.
Individuella STOPP-knappar använder respektive servos STOPP-ID. `STOP ALL`
stoppar även alla stegmotorer och låser därför elbow tills kortet startas om.

För att prova själva handposen:

```sh
python3 thumbs_up_demo.py --live --verified hand
```

Använd först `ÖPPNA HAND`, sedan `TESTA TUMMEN UPP`. Dessa knappar skickar
inga kommandon till armmotorerna.

## 5. Kör hela demon

När demots motorer har verifierats: återställ armens referensläge, starta
om elbow- och handkortet och öppna demoprogrammet på nytt. Kör sedan:

```sh
python3 thumbs_up_demo.py --live \
  --verified updown upper elbow wrist hand \
  --updown-target 10 \
  --wrist-target 3 \
  --upper-target 3 \
  --elbow-target 5 \
  --speed 1
```

Byt tecken på stegmotorernas mål om den fysiska positiva riktningen är fel.
Wrist använder endast positiva logiska vinklar. Börja
gärna första kompletta provet med `2°` eller `3°` på samtliga mål.

`STOPP ALLT` skickar STOPP till alla fyra stegmotorer, fingrarna och
handleden. Vid CAN- eller programfel ska den fysiska strömbrytaren användas.
Elbow körs sist bland stegmotorerna eftersom dess STOPP förblir låst till nästa
omstart.

Starta om elbow-kortet och demoprogrammet före varje ny live-demo efter att
referensläget återställts. Om wrist-rörelsen avbryts krävs även omstart av
handkortet för att återställa dess startläge.

## CAN som används

| Funktion | Actuation | STOPP | Status | STOPP-kvitto |
| --- | ---: | ---: | ---: | ---: |
| Axel up/down | `0x220` | `0x120` | `0x4A2` | `0x3A0` |
| Axel left/right | `0x221` | `0x121` | `0x4A3` | `0x3A1` |
| Överarmsrotation | `0x222` | `0x122` | `0x4A1` | `0x3A2` |
| Elbow/bicep | `0x240` | `0x140` | `0x4A0` | `0x3A3` |

Wrist använder `0x260` och STOPP `0x160`. Fingerkommandon använder
`0x261`–`0x265`; individuella finger-STOPP använder `0x162`–`0x166` i samma
ordning. Alla fingrar stoppas med `0x161`. Actuation-payload är två
little-endian 32-bitars floats: absolut vinkel och positiv hastighet.

Elbow-protokollet är redan implementerat i branchens firmware: kommando
`0x240`, STOPP `0x140`, vinkelstatus `0x4A0` och token-kvitto `0x3A3`.
Om panelen visar att färsk elbow-status saknas, kontrollera att elbow-kortet
kör branchens open-loop-firmware och att `0x4A0` kommer fram på `can0`.
Programmet kan inte fastställa vilken firmware som finns på det fysiska kortet.

## Tester utan hårdvara

Från repots rot:

```sh
python -m unittest discover -s motor_test -v
```
