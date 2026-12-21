# Shoulder-motortest på Jetson Orin

Felsökningslogg för ESP-WROVER, Motor Control och CAN-bussen i AURORA-HT26. Uppdaterad 1 december 2026.

## Status vid senaste kontrollen

- ESP-WROVER kör shoulder-firmwaren med open-loop och separat STOP-bekräftelse.
- Efter senaste omstarten var Orins CAN-sändkö tom. Alla tre shoulder-axlar skickade telemetri och vänster/höger svarade på STOP med `0x3A1`.
- Motor Control startades sedan på Orins skrivbord i live-läge med **upp/ned, vänster/höger och överarmsrotation** valbara.
- Vi bekräftade att DIR för vänster/höger växlar mellan cirka **3,3 V och 0 V vid rätt driver** med motormatningen frånkopplad. Kvar är att mäta **DIR och STEP samtidigt** och förklara varför motorn enligt testet ibland gick åt samma fysiska håll.

## Flasha ESP-WROVER

Bygg och flasha från `robot_shoulder_module` med PlatformIO. Motormatningen ska vara fysiskt frånkopplad innan flashning eller omstart av ESP:n. I det här testet satt ESP-WROVER:s USB-till-UART-adapter på **COM12**. **COM13** hörde till Orins USB-enhet. Kontrollera porten om kablarna har flyttats. [Shoulder-modulens dokumentation](../robot_shoulder_module/readme.md)

```powershell
cd .\robot_shoulder_module
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e shoulder_esp32 -t upload --upload-port COM12
```

Bygget gick igenom, esptool verifierade flashskrivningen och ESP:ns startlogg visade det nya byggets ELF-hash. Open-loop är aktiverat med `kEnableOpenLoopControl = true`. Elbow kräver egen firmware på sin separata ESP32-C3 och ingick inte i de verifierade shoulder-testerna. [Shoulder-konfigurationen](../robot_shoulder_module/main/robot_shoulder_module.c)

## Starta Motor Control på Orin utan internet

Orin nås lokalt via USB på `192.168.55.1` med kontot `bigboyorin`. Motor Control behöver bara `motor_control.py` från repot. Vi använde Orins befintliga Python-miljö under `~/LIMB-HT25/src/.venv`, där både Tkinter och `python-can` 4.6.1 finns. `candump` fanns redan installerat. Det behövdes inga internetnedladdningar för att köra panelen. [Motor Control](motor_control.py)

Om filen behöver uppdateras, kör detta från repots rot i Windows PowerShell:

```powershell
scp .\motor_test\motor_control.py bigboyorin@192.168.55.1:~/
ssh bigboyorin@192.168.55.1
```

Kör sedan på Orin. De här displayvariablerna användes för att öppna fönstret på Orins skrivbord från SSH.

```bash
# Demoläge
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority \
  ~/LIMB-HT25/src/.venv/bin/python ~/motor_control.py

# Live-läge för alla tre shoulder-axlarna
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority \
  ~/LIMB-HT25/src/.venv/bin/python ~/motor_control.py \
  --live --channel can0 --verified updown leftright upper
```

Panelen startar i demoläge utan `--live`. Live-läget visar en testbänksdialog och `--verified` anger vilka axlar som får väljas. När panelen startades med bara `--verified updown` var vänster/höger och överarmsrotation gråmarkerade. För fysisk körning ska axlarna kontrolleras på en obelastad testbänk med fysisk frånkoppling av motormatningen tillgänglig. Roboten ska vara fristående från en person. [Testbänksinstruktionerna](README.md)

## CAN-protokoll och STOP-bekräftelse

Orin använder klassisk CAN vid **1 Mbit/s** på `can0`. Varje shoulder-axel skickar ungefär **100 vinkelramar per sekund**. I open-loop är **Estimated** en skattning från räknade STEP-pulser och startläget, även om motormatningen är frånkopplad och motorn står still. [CAN-ID:n i koden](../components/can_driver/include/can_driver.h) · [Open-loop-styrningen](../robot_shoulder_module/main/open_loop_stepper.c)

| Axel | Argument | Körkommando | STOP | STOP-svar | Vinkeltelemetri |
|---|---|---|---|---|---|
| Shoulder upp/ned | `updown` | `0x220` | `0x120` | `0x3A0` | `0x4A2` |
| Shoulder vänster/höger | `leftright` | `0x221` | `0x121` | `0x3A1` | `0x4A3` |
| Överarmsrotation | `upper` | `0x222` | `0x122` | `0x3A2` | `0x4A1` |
| Elbow | `elbow` | `0x240` | `0x140` | — | `0x4A0` |

Ett körkommando innehåller åtta databyte. Först kommer målvinkel i grader, sedan positiv hastighet i grader per sekund, båda som 32-bitars little-endian-flyttal. Till exempel ger `−0.5°` och `0.5°/s` bytes `00 00 00 BF 00 00 00 3F`. Med mål `+0.5°` blir det `00 00 00 3F 00 00 00 3F`. Mottagaren väljer axel efter CAN-ID och avkodar båda talen. [Pythonpanelens kod](motor_control.py) · [ESP:ns CAN-mottagare](../robot_shoulder_module/main/robot_shoulder_module.c)

Motorpanelen använder ett fyrabytesvärde i varje shoulder-STOP. ESP:n skickar tillbaka samma värde på axelns STOP-svars-ID när STEP-utgången har stängts av. Panelen visar `STOP confirmed` vid matchning eller timeout efter en sekund. Äldre tomma STOP-ramar fungerar fortfarande och ger ett svar med fyra nollbyte. Elbow använder den tidigare tomma STOP-ramen. **STOP ALL** och stängning av livepanelen skickar STOP till alla fyra axel-ID:n. [Protokollet för testpanelen](README.md)

**`TX submitted`** betyder att Linux tog emot ramen för sändning. **`STOP confirmed`** betyder att shoulder-firmwaren tog emot och behandlade det matchande kommandot. Den fysiska motorns position och rörelse behöver kontrolleras separat. [Linux SocketCAN-dokumentation](https://docs.kernel.org/networking/can.html)

## CAN-felsökning

Följande kommandon läser status, sändkö och telemetri utan att skicka ett CAN-kommando:

```bash
ip -d -s link show dev can0
tc -s qdisc show dev can0
timeout 3s candump -e 'can0,4A2:7FF,4A3:7FF,4A1:7FF,#1FFFFFFF'
```

### Vad vi såg

- Vid vissa tillfällen försvann all shoulder-telemetri och Orin visade bland annat `ERROR-WARNING` eller `ERROR-PASSIVE`. ESP:ns automatiska återhämtning från `BUS-OFF` var avstängd i det flashade bygget. Bortfall av logikmatning, CAN-kontakt och ESP:ns CAN-tillstånd var möjliga förklaringar. [Espressifs TWAI-dokumentation](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32/api-reference/peripherals/twai.html)
- Vid andra tillfällen fortsatte Orin ta emot omkring 300 telemetriramar per sekund, men TX-räknaren stod still och paket blev kvar i sändkön. Vi såg exempelvis 2, 6, 9 och 11 väntande paket. I en passiv femsekundersmätning såg vi 12 bitstuffningsfel och 2 ramformatfel.
- Sändköstatistiken visar antal och storlek utan ram-ID eller data. Panelens logg visade bland annat ett `0x221`-kommando till `+0.10°` med `1.00°/s` och två `0x121`-STOP med timeout. Loggen visar vad panelen lämnat till Linux. Det exakta innehållet i kön gick därför inte att fastställa. Utgå från att fastnade paket kan innehålla ett rörelsekommando. [Linux beskrivning av köstatistik](https://docs.kernel.org/next/networking/netlink_spec/tc.html)
- Orin kör Jetson Linux **R35.4.1**, kärna **5.10.120-tegra** och drivrutinen `mttcan`. Ett liknande problem med fastnade sändbuffertar har rapporterats för den versionen. Att omstart av `can0` återställde sändningen gör drivrutinens sändsida till en möjlig del av problemet. Vi har ännu inte isolerat grundorsaken. [Rapport i NVIDIAs utvecklarforum](https://forums.developer.nvidia.com/t/orin-can-bus-not-recovering-from-error-passive/291426)
- Orin var inställd på **74 % samplingspunkt**, medan den flashade ESP:n använde **80 %**. Med motormatningen frånkopplad testade vi **74 % → 80 % → 74 %**. Alla tre faser gav **9 av 9 STOP-svar**, sammanlagt **27 av 27**, och **0 mottagningsfel**. Sändkön tömdes och Orin återställdes till 74 %. Testet återskapade inte felet och gav inget stöd för att samplingspunkten ensam orsakade det.

### Återställa en fastnad kö

**Koppla från motormatningen fysiskt först.** Låt Orin, ESP:n och CAN-transceivrarna ha logikmatning och behåll kablarna på plats. Starta sedan om det redan konfigurerade gränssnittet på Orin:

```bash
sudo ip link set dev can0 down && sudo ip link set dev can0 up
tc -s qdisc show dev can0
```

Ange eventuellt `sudo`-lösenord i Orins terminal. Kontrollera `backlog 0b 0p`, färsk vinkeltelemetri och matchande STOP-svar innan fortsatt motorprov. Om ESP:n är tyst efter ett CAN-avbrott, kontrollera logikmatningen och CAN-kopplingen innan ni startar om ESP:n med motormatningen frånkopplad.

För vidare felsökning av själva bussignalen är Orins **`CAN0_DOUT` J30 pinne 31** på det AGX Orin Developer Kit vi identifierade. Mät den tillsammans med `CAN_H` och `CAN_L` vid transceivern när kön sitter fast. Korta pulser på `CAN0_DOUT` kan vara kvittenser till inkommande telemetri. För felsökningen behöver vi se om Orin driver en hel ram. Kontrollera också gemensam GND och en 120 Ω-terminering i varje ände av bussen. [NVIDIAs CAN-guide för kortet](https://docs.nvidia.com/jetson/archives/r35.4.1/DeveloperGuide/text/HR/ControllerAreaNetworkCan.html#jetson-platform-details) · [Projektets CAN-kopplingsexempel](../components/can_driver/example/README.md)

## Riktning och felsökning med DIR och STEP

**Target är ett absolut mål relativt kortets startläge.** Riktningen bestäms av skillnaden mellan `Target` och `Estimated`. Till exempel är `−0.50° → +0.50°` ökande och `0.00° → −0.50°` minskande. Att ändra siffran i rutan gör inget förrän man trycker på **START SELECTED**. GUI:t tillåter högst 5° förändring per kommando, mål inom ±10° från startläget och positiv hastighet upp till 1°/s. GUI:t skickar STOP efter sju sekunder. [Motor Control](motor_control.py)

| Axel | STEP | DIR | DIR för minskande vinkel | DIR för ökande vinkel |
|---|---|---|---|---|
| Shoulder upp/ned | GPIO19 | GPIO18 | Låg | Hög |
| Shoulder vänster/höger | GPIO0 | GPIO4 | Hög | Låg |
| Överarmsrotation | GPIO15 | GPIO2 | Hög | Låg |

Tabellen visar logiknivån i den aktuella firmwaren. Vilken nivå som ger fysisk rörelse uppåt eller åt en viss sida beror på riggens inkoppling. ESP:n ställer DIR före stegpaketet. [Axelkonfiguration](../robot_shoulder_module/main/robot_shoulder_module.c) · [STEP- och DIR-styrningen](../robot_shoulder_module/main/open_loop_stepper.c)

### Vad vi verifierade

1. De första loggade målen `−0.10°` och `−0.50°` skickades till **vänster/höger** (`0x221`). Upp/ned (`0x220`) var avmarkerad. Målen låg längre åt samma håll.
2. Ett senare test skickade `−0.50°` och därefter `+0.10°` till vänster/höger. ESP:n rapporterade därefter `+0.10°` och gav en matchande STOP-bekräftelse. Det verifierade att den skattade positionen ändrades i motsatt riktning. En fysisk riktning kunde inte fastställas från telemetrin.
3. En äldre kommentar i Git beskrev GPIO4 som en pinntilldelning att verifiera mot kretskortslayouten. Med all matning av var det kontinuitet mellan **ESP:ns GPIO4** och **DIR på rätt vänster/höger-driver**.
4. Med ESP:ns logikmatning på och motormatningen frånkopplad gav minskande mål **cirka 3,3 V på DIR** och ökande mål **cirka 0 V** vid drivern. När bara texten i Target ändrades och START ännu inte tryckts låg DIR kvar på förra nivån, enligt förväntan.
5. Vid ett rapporterat fysiskt prov gick motorn upp vid målet `−0.50°` och DIR gick hög. Vi har ännu ingen samtidig mätning av DIR och STEP som förklarar varför motorn också rapporterades gå åt samma fysiska håll vid ett motsatt mål.

### Nästa mätning

Håll **motormatningen fysiskt frånkopplad** och använd oscilloskop eller logikanalysator vid **samma vänster/höger-driver**. Låt logikmatningen vara på.

1. Anslut kanal 1 till **DIR från GPIO4**, kanal 2 till **STEP från GPIO0**, och använd driverns GND som referens.
2. Välj bara **Shoulder left/right**. Använd `0.5°/s`, börja från en känd skattad vinkel och fånga den första stigande STEP-flanken vid test mellan `+0.50°` och `−0.50°` i båda riktningarna.
3. Kontrollera att DIR är **hög när STEP börjar mot det lägre målet** och **låg när STEP börjar mot det högre målet**. Multimetern visar den kvarvarande DIR-nivån men kan missa vad som hände precis vid STEP.
4. Om båda mätbilderna stämmer undersöker vi driverns riktningstolkning vid normal matning. Hittills motiverar mätningen ingen ändring av GPIO eller polaritet i koden.

ESP:n räknar stegen också i ett prov utan motormatning. Före nästa fysiska rörelseprov behöver axeln därför återgå till ett känt, säkert fysiskt startläge och ESP:n startas om där så att skattningen får rätt nollpunkt.
