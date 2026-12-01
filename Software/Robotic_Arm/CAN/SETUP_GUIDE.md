# CAN Debug Guide - AGX Orin <-> CAN Bus <-> ESP32
This guide is to help with debugging the robotic arm's CAN - system.
The goal is not primarly to move or controll the arm, but to confirm the communication between the AGX ORIN <-> CAN-Buss <-> ESP32-nodes is stable and free from inormalitise.

## Setup från Windows

Starta Orin, anslut USB-C och kör kommandona från `CAN`-mappen i PowerShell.

```powershell
.\setup_can.ps1                   # Konfigurera Orins can0 på 1 Mbit/s
.\setup_can.ps1 -Action Listen     # Visa CAN-trafik och felramar
.\setup_can.ps1 -Action TestElbow  # Konfigurera can0 och kör tio ekotester
```

Ange `-Orin användare@adress` om Orin har en annan adress. Lägg till `-RecoverCan0` om sändkön har fastnat efter `BUS-OFF`.

Scriptet använder ESP-IDF v6.1. Det väljer `esp32c3` för Elbow och handmodulerna samt `esp32` för Shoulder. Välj kortets faktiska COM-port när du flashar.

```powershell
.\setup_can.ps1 -Action Flash -Module Elbow -Port COM10
.\setup_can.ps1 -Action Flash -Module Shoulder -Port COM12
```

Om PowerShell blockerar scriptfilen, kör `powershell.exe -ExecutionPolicy Bypass -File .\setup_can.ps1` med samma parametrar.

För Shoulder, låt `-Action Listen` rulla och tryck på EN/RESET på kortet. `123 [4] 11 22 33 44` bekräftar att uppstartsramen nådde Orin. Låt motormatningen vara av under testet.

## Automatiserat CAN-test för Bicep V3.0

Anslut Orin och armbågen via varsin matad transceiver. Koppla CANH, CANL och gemensam GND. Låt övriga CAN-noder och armbågens 24 V-matning vara urkopplade. USB-C driver ESP32-C3. På J5 är pin 1 TX, pin 2 RX, pin 3 3,3 V och pin 4 GND. På AGX Orin är J30 pin 31 CAN0_DOUT och pin 29 CAN0_DIN. Med båda noderna strömlösa ska termineringen mellan CANH och CANL mäta ungefär 60 Ω.

Flasha aktuell CAN-testfirmware för `robot_elbow_module` med `esp32c3` och legacy-motorstyrning avstängd. Kör sedan följande **på Orin** från katalogen som innehåller både `test_elbow_can.py` och `agx_setup_can.sh`.

```bash
sudo python3 test_elbow_can.py
```

Scriptet konfigurerar `can0` för 1 Mbit/s och skickar tio `0x555`-ramar med åtta slumpmässiga byte per ram. Armbågen svarar med samma data på `0x556`. Ett godkänt test kräver tio matchande svar, `ERROR-ACTIVE` och oförändrade CAN-felräknare. Använd `python3 test_elbow_can.py --no-setup` om `can0` redan är konfigurerat.

| Resultat | Kontroll |
| --- | --- |
| `can0` saknas eller setupen avbryts | Kontrollera att CAN0 är aktiv i Orins device tree och att `mttcan` kan laddas. |
| Uteblivet svar med ökande TX-fel eller `bus-off` | Kontrollera båda transceivrarnas matning, GND, CANH/CANL och terminering. Starta om armbågen när `can0` är uppe och kör om testet. |
| Uteblivet svar utan nya CAN-fel | Läs USB-monitorn. Om armbågen loggar `ID=0x555`, kontrollera att aktuell testfirmware är flashad och om armbågen loggar `CAN test reply failed`. |

## 0. Safety first
During CAN-debugging:
- Do NOT connect the motors if there is a risk that they can start moving.
- Start the debugging with the arm turned off.
- Power the ESP32 seperat with an USB-C from the computer.
- Do NOT send actuation-messages under the first debugging stages.
- Start with ONE ESP32-node at a time.

Our goal:
1. Start `can0` on Orin.
2. See CAN-trafic.
3. Control CAN-state and error counters.
4. Be able to tell if an ESP32/transceiver/cabel causes problem.

## 1. The chain

AGX Orin
   |
SocketCAN / can0
   |
CAN controller
   |
CAN transceiver
   |
CAN-H / CAN-L
   |
CAN transceiver
   |
ESP32

When the full arm is used:

                     +--> ESP32 shoulder
                     |
AGX Orin --> CAN BUS +--> ESP32 elbow
                     |
                     +--> ESP32 wrist
                     |
                     +--> ESP32 hand

The project uses a classic CAN 2.0 with standard 11-bit CAN IDs and max 8 databites per CAN-frame.

## 2. Important Files'
### `agx_setup_can.sh`
Detta script:

- kontrollerar CAN-controller på Orin
- konfigurerar CAN-pinnar
- laddar Linux CAN-drivrutiner
- skapar `can0` och `can1`
- sätter bitrate
- aktiverar error reporting
- aktiverar automatisk Bus-Off recovery

Normalinställningen i filen är:

bash
ip link set can0 up type can bitrate 1000000 berr-reporting on restart-ms 100


Det betyder:

- bitrate = 1 Mbit/s
- CAN error reporting = på
- om Orin går Bus-Off försöker den återstarta CAN efter 100 ms

### `can_socketcan.py`
Python-wrapper runt SocketCAN. Den används senare för att läsa/skicka CAN-meddelanden från Python.

Använd inte den som första felsökningsmetod. Första felsökningen görs med `ip` och `candump`.

### `can_message_parser.py`
Tolkar CAN ID + bytes till begriplig data.

OBS: Dokumentationen och parsern verkar inte vara helt synkroniserade för vissa meddelanden, framför allt IMU och pressure. Kontrollera därför ESP32-koden innan parsern används som facit.

### `test_socketcan.py`
Kör inte denna fil först. Den innehåller testmeddelanden som inte helt matchar robotens verkliga CAN-protokoll.

## 3. Control physical CAN-bus
### 3.1 Turn of the power
All electronic on the CAN-bus should be turned of when the resistans is measured.

### 3.2 Measure Resistans between CAN-H and CAN-L

Use a multimeter for example to measure the resistance between CAN-H/L
Expected value with two 120 Ohm terminals: 60 Ohm

Interpretation:
~60 Ohm     = normal
~120 Ohm    = probably only one terminal
~40 Ohm     = probably three terminal
OL/high     = terminal missing or distrubtion


## 4. Connect ONE ESP32
First test setup:
Connect your computer with one ESP32 via an USB cabel so that the microcontroller has power and we can open a serial monitor in later steps. Your setup chain should look like this:

Laptop
  |
USB-C
  |
ESP32
  |
CAN transceiver
  |
CAN-H =================== CAN-H
CAN-L =================== CAN-L
  |
CAN transceiver
  |
AGX Orin

*Make sure the motors is not active.


## 5. Start CAN on the Orin
If you have not used the AGX Orin before you need to do some setup first. You could either:
  - Connect a screen,mouseand keyboard directly connected to the AGX ORIN, or 
  - Connect from a laptop.

For this setup guide the laptop method is used with VS Code and the Remote - SSH extension.

### SETUP:

#### Step 1: Install VS CODE and Remote - SSH.
   Install:
   - Visual Studio Code
   - The VS Code extension 'Remote - SSH'

#### Step 2: Start the Orin
   1. Connect power supply to the AGX Orin 
   2. Connect the laptop to the AGX Orin using USB-C port used for device mode/SSH.
   3. Start the AGX Orin
   4. Wait until the system has finished booting.
   Hardware layout: https://docs.nvidia.com/jetson/agx-orin-devkit/user-guide/latest/hardware_layout.html

#### Step 3: Verify the USB Connection
   Expected adresses are:
   Orin address: 192.168.55.1
   Laptop:       192.168.55.100

   To see that the AGX Orin is correctly connected and working open windows powershell and run:
      ping 192.168.55.1
   You should receive:
     Reply from 192.168.55.1: bytes=32 time<1ms TTL=64
   This means the Jetson is turned on and the USB connection is working correctly.
   If you get `request time out` or similar then the USB/startup/power need to be troubleshoot. 

#### Step 4: Test the SSH Connection
   Open VS Code/powershell  terminal and run: 
   ```bash
    ssh bigboyorin@192.168.55.1
   ```
   The first time you connect a message simliar to this may appear: 
      Are you sure you want to continue connecting?
   Write in the terminal "yes"
   Then write in the password(written on the Orin harware)

#### Step 5: Connect using VS Code
   Open VS Code and press:
   "Ctrl + Shift + P" and search for "Remote-SSH: Connect to Host..." and write:
      bigboyorin@192.168.55.1
   A new window with direct connection to Orin will open.
   
#### Step 6: Verify the connection.
   In the new window(SSH connection) open a new terminal and run:
   ```bash
      whoami
      hostname
      uname -a
   ```
   The output should confirm that the terminal belong to the AGX Orin and not the Windows laptop.

#### Step 7: Find the project root
   Run:
   ```bash
      pwd
      ls
   ```
   In the setup tested here the project folder was:
   LIMB-HT25
   Enter the project folder:
   ```bash
      cd LIMB-HT25
      ls
   ```
   This map contains scripts, src, docs and README.md file. 

#### Step 8: Verify that CAN interface exists
Before starting the CAN interface verify that the CAN interface are available. Run the following code and you should see can0, can1:

```bash
ip link show
```

If can0 or can1 does not appear when running ip link show, load the CAN driver manually:
```bash
sudo modprobe mttcan
```
Then check again: 
```bash
ip link show
```

#### Step 9: Inspect the CAN setup script
Once both can0/1 are available run the CAN setup script from the project root directory:
```bash
cd scripts
ls
```
The folder should cotain:
agx_setup_can.sh
Before running the script inspect it:
```bash
   cat agx_setup_can.sh
```
#### Step 10: Run the CAN setup script
Inside the scripts folder run:
```bash
   sudo ./agx_setup_can.sh
```
Or if you are in the project folder root run:
```bash
   sudo scripts/agx_setup_can.sh
```
Then verify that the CAN interfaces are UP:
```bash
   ip link show
```
Expected result:
can0: <NOARP,UP,LOWER_UP,ECHO>
can1: <NOARP,UP,LOWER_UP,ECHO>
If not UP, troubleshoot the CAN setup before continuing.

## 6. Control CAN-state

Run:
```bash
ip -d -s link show can0
```
Look for:
state ERROR-ACTIVE
bitrate 1000000
berr-counter tx 0 rx 0

Also inspect:
bus-errors
error-warn
error-pass
bus-off

Preferred state during normal operation: `ERROR-ACTIVE`.
IF the interface is in ERROR-PASSIVE or BUS-OFF, there is a communication problem that should be investigated before continuing.  

## 7. Listen to CAN-trafic
Now that `can0/1` has been created and the CAN state has been checked, the next step is to check if the AGX Orin is actually receiving CAN messages.
First we have to verify that the can utils are installed:
```bash
   which candump
   which cansend
```
Expected output:
/usr/bin/candump
/usr/bin/cansend

If not run the following to install the can-utils:
```bash
   sudo apt update
   sudo apt install can-utils
```
### Test 1: Listen on can0
Open terminal 1:
```bash
candump -e -x 'can0,0:0,#FFFFFFFF'
```
Stop candump with Ctrl + C

### Test 2: Check traffic in both directions with the elbow

Keep `candump` running and reset the elbow. Its startup frame is `123 [4] 11 22 33 44`. In a second Orin terminal, send a diagnostic request to the updated elbow firmware.

```bash
cansend can0 555#0102030405060708
```

The elbow USB monitor should log `CAN RX | ID=0x555 | DLC=8`. Look for the elbow's reply in `candump`.

```text
can0  556  [8]  01 02 03 04 05 06 07 08
```

`candump` can also show the locally sent `0x555` frame. The matching `0x556` reply confirms the round trip.

Now check the counter again:

```bash
ip -d -s link show can0
```

## 8. Control error during CAN - trafic
In Terminal 1 RUN:
```bash
candump -x can0
```
In Terminal 2 RUN:
```bash
watch -n 1 'ip -d -s link show can0'
```
CAN-status updates now every sec. In Terminal 2 look for:
state ERROR-ACTIVE
berr-counter tx 0 rx 0
bus-errors 0
error-pass 0
bus-off 0

This is good. If berr-counter, bus-errors, error-warn/pass or bus-off should not increase weirdly.
TX and RX should increase as CAN frames is send back and forth. 

## 9. Setup ESP-IDF
The ESP32 nodes in this project use native ESP-IDF.
If ESP-IDF is already installed and working, skip to the next step.

### 9.1 Check if ESP-IDF is installed
In VS Code check if the **ESP-IDF Explorer** icon is available in the left sidebar.
You can also open Powershell and check the installed ESP-IDF versions using the Espressif Installation manager:
For example:
```powershell
& 'C:\Users\<USERNAME>\.espressif\eim_gui\eim-gui-windows-x64-v0.20.0.exe' list
```
The output should look similar to:
installed versions:
v6.1 selected [ok] [...]

Use ESP-IDF v6.1 to match the verified firmware builds and `setup_can.ps1`.

### 9.2 If ESP-IDF VS Code extension is not insalled
Go to extensions and install ESP-IDF extension by Espressif Systems. If opening the page causes issues or you have problem with it open Powershell and run:
```bash
code --install-extension espressif.esp-idf-extension
```
Then restart VS Code, press `CTRL + SHIFT + P` and search for:
`ESP-IDF: Open ESP-IDF Installation Manager`

This opens the ESP-IDF Installation Manager.
If the Installation Manager opens correctly, check if ESP-IDF v6.1 is already installed.
Install the following if needed:
- ESP-IDF version `v6.1`
- Targets `esp32c3` and `esp32` if you are also building the revised shoulder PCB
- Required tools and prerequisites

If the Installation Manager does not open correctly and gets stuck on:
Running GUI...

Continue with step 9.3 and install ESP-IDF through PowerShell instead.

### 9.3 If ESP-IDF is not installed or the Installation Manager GUI does not work
Check available commands and then currently installed versions:
```powershell
& 'C:\Users\<USERNAME>\.espressif\eim_gui\eim-gui-windows-x64-v0.20.0.exe' --help
& 'C:\Users\<USERNAME>\.espressif\eim_gui\eim-gui-windows-x64-v0.20.0.exe' list
```
To install ESP-IDF v6.1 for ESP32-C3
```powershell
& 'C:\Users\<USERNAME>\.espressif\eim_gui\eim-gui-windows-x64-v0.20.0.exe' install `
  --idf-versions v6.1 `
  --target esp32c3 `
  --install-all-prerequisites true
```
For the revised shoulder, use `--target esp32` in the install command.

After installation is complete check again:
```powershell
& 'C:\Users\<USERNAME>\.espressif\eim_gui\eim-gui-windows-x64-v0.20.0.exe' list
```

### 9.4 Open an ESP-IDF terminal
In the ESP-IDF Explorere select:
`Open ESP-IDF Terminal`
And verify the ESP-IDF environment

```bash
idf.py --version
```
You should receive the version and not `idf.py is not recognized`, then you are not in the activated ESP-IDF environment.
Once `idf.py --version` works, the ESP-IDF environment is activated.
Continue with step 9.5 to verify the target for the PCB you are building.

### 9.5 Select the ESP-IDF target for the PCB

| PCB | ESP-IDF target |
| --- | --- |
| Revised shoulder (`revisedShoulder-1.pdf`) | `esp32` |
| Bicep Module V3.0, legacy shoulder and elbow, hand nodes | `esp32c3` |

Inside the ESP-IDF terminal, first check if the environment already has a target set:

```powershell
echo $env:IDF_TARGET
```
If the output is a target for a different PCB, clear the environment override.
```powershell
Remove-Item Env:IDF_TARGET
```

Then check again:
```powershell
echo $env:IDF_TARGET
```

From the module directory, select the target for the PCB. For the revised shoulder use `idf.py set-target esp32`. For an ESP32-C3 node use the following command.
```powershell
idf.py set-target esp32c3
```

The revised shoulder uses its UART0 pins for CAN. Observe its test frame on the CAN bus. See the [shoulder README](robot_shoulder_module/readme.md) and [elbow README](robot_elbow_module/readme.md) for the pinouts and board-specific setup.

## 10. Hand module follow-up

Så nu vill vi fokusera på ACK/TX-vägen från hand-modulen, inte på programlogiken.
Jag skulle göra felsökningen i den här ordningen: först stäng av all ström, sedan mäta resistansen mellan CAN-H och CAN-L för att verifiera termineringen, och därefter kontrollera att hand-modulens transceiver verkligen är korrekt ansluten både till bussen och till ESP32:ns TX/RX. När den delen ser rätt ut startar vi upp systemet igen och kör exakt samma 261#00-test.

Orin använder just nu:

```text
restart-ms 100
```

Det gör att:

```text
CAN error
↓
Bus Off
↓
100 ms
↓
automatisk restart
↓
CAN försöker fungera igen
```

Det betyder att ett allvarligt problem kan döljas eftersom kommunikationen kommer tillbaka automatiskt.

Under felsökning:

- notera varje gång Bus-Off inträffar
- kontrollera hur ofta det händer
- ändra inte recovery-logiken direkt utan dokumentera först beteendet

ESP32-noderna kan också ha egen Bus-Off recovery via config.

Kontrollera för varje ESP32:

```text
Bus-Off recovery enabled? YES / NO
```
