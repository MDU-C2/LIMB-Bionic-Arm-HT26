# Hela armen + tummen upp – demo utan encoders

![Rörelsesekvens för demon](demo_sequence.png)

Bilden är en konceptuell förklaring av kodens ordning, inte en mekanisk
ritning av den riktiga armen.

## Vad demon gör

Programmet kör bara en armmotor i taget:

1. Öppnar handen.
2. Lyfter axeln `updown` till standardmålet `+10°`, uppdelat i `+5°` och
   `+10°`.
3. Kör `leftright` till `+3°` och tillbaka till `0°`.
4. Roterar överarmen till `+3°` och tillbaka till `0°`.
5. Böjer elbow/bicep till `+5°`.
6. Stoppar varje motor med ett bekräftat STOPP och gör sedan tummen upp.

Alla fyra stegmotorer kör utan fysiska encoders. Vinkelramarna på CAN är
endast uppskattningar från skickade stegpulser. Om en motor kärvar vet
programmet alltså inte armens verkliga position.

## Hårda säkerhetsgränser

- Absolut testområde: `-10°` till `+10°` från kortets bootläge.
- Högst `5°` per delkommando.
- Högst `1°/s`.
- En armmotor rör sig åt gången.
- Färsk open-loop-status krävs från samtliga fyra motorer före start.
- Varje motor måste bekräfta STOPP innan nästa motor startar.
- Saknad status, timeout eller saknat STOPP-kvitto avbryter hela demon.

Kör inte denna firmware med armen monterad på en person. Ha en fysisk
strömavstängning som inte är beroende av CAN eller Python-programmet.

## Information ni måste kontrollera

Innan full demo måste ni veta:

- Vilket tecken, `+` eller `-`, som ger önskad riktning för var och en av de
  fyra armmotorerna.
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

Handkortet är ESP32-C3: CAN TX GPIO 6, CAN RX GPIO 10 och finger-servo GPIO
0–4.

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

## 3. Verifiera varje motor med endast 1°

```sh
python3 motor_control.py --live --verified updown leftright upper elbow
```

Välj endast en motor åt gången. Använd hastighet `0.5` och mål `+1`. Tryck
STOPP och kontrollera STOPP-kvittot. Shoulder-motorerna kan sedan provas med
`-1`. Oskars RMT-styrning för elbow låser däremot STOPP fram till omstart:
bryt motorströmmen, för tillbaka leden till referensläget, starta om elbow-
kortet och prova därefter `-1`. Skriv ned vilket tecken som ger önskad riktning
för varje motor. Fortsätt inte om någon riktning, GPIO eller STOPP-bekräftelse
är fel.

## 4. Verifiera handen separat

```sh
python3 thumbs_up_demo.py --live --verified hand
```

Använd först `ÖPPNA HAND`, sedan `TESTA TUMMEN UPP`. Dessa knappar skickar
inga kommandon till armmotorerna.

## 5. Kör hela demon

När alla riktningar har verifierats:

```sh
python3 thumbs_up_demo.py --live \
  --verified updown leftright upper elbow hand \
  --updown-target 10 \
  --leftright-target 3 \
  --upper-target 3 \
  --elbow-target 5 \
  --speed 1
```

Byt tecken på respektive mål om den fysiska positiva riktningen är fel. Börja
gärna första kompletta provet med `2°` eller `3°` på samtliga mål.

`STOPP ALLT` skickar STOPP till alla fyra stegmotorer, fingrarna och
handleden. Vid CAN- eller programfel ska den fysiska strömbrytaren användas.
Elbow körs sist bland armmotorerna eftersom dess STOPP förblir låst till nästa
omstart.

## CAN som används

| Funktion | Actuation | STOPP | Status | STOPP-kvitto |
| --- | ---: | ---: | ---: | ---: |
| Axel up/down | `0x220` | `0x120` | `0x4A2` | `0x3A0` |
| Axel left/right | `0x221` | `0x121` | `0x4A3` | `0x3A1` |
| Överarmsrotation | `0x222` | `0x122` | `0x4A1` | `0x3A2` |
| Elbow/bicep | `0x240` | `0x140` | `0x4A0` | `0x3A3` |

Fingerkommandon använder `0x261`–`0x265` och alla fingrar stoppas med
`0x161`. Actuation-payload är två little-endian 32-bitars floats: absolut
vinkel och hastighet.
