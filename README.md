# Robotic Arm Control (v3)

Web control panel and Arduino firmware for a 6-servo robotic arm.

## Folder

| Path | What it is |
|---|---|
| `firmware/RoboticArm/RoboticArm.ino` | Arduino firmware (USB + Bluetooth, sequences, motor test) |
| `server.js` | Node.js web server (Express + Socket.io) |
| `arm-link.js` | Reliable serial link to the Arduino (ids, one command at a time, STOP first) |
| `public/` | Web page (`index.html`, `client.js`, `style.css`) |
| `firmware/ArmHotspot/` | ESP32 on the arm: Wi-Fi hotspot, control page, MQTT broker |
| `firmware/GloveHotspot/` | ESP32 on the glove: MPU6050, flex sensor, mode switch |
| `firmware/ArmArduino/` | Arduino firmware for the glove and for `usb-panel/` |
| `firmware/ArmController_ESP32/` | Arm driven directly by one ESP32, no Arduino (USB) |
| `firmware/ServoTest/`, `tools/servo-test/` | Test of one servo |
| `usb-panel/` | USB web page with calibration of each joint |
| `tools/make_calibration.js` | Copies the calibration into `ArmHotspot` |
| `docs/` | Wiring diagrams and the glove guide |
| `old/` | Old sketches, for reference only |

There are two control systems. They use **different Arduino firmware**:

| System | Arduino firmware | Start |
|---|---|---|
| USB control panel (v3) | `RoboticArm.ino` | sections 1 to 3 below |
| Wireless glove and phone page | `ArmArduino.ino` | [docs/glove.md](docs/glove.md) |

## 1. Flash the Arduino

1. Open `firmware/RoboticArm/RoboticArm.ino` in the Arduino IDE.
2. Select **Tools > Board > Arduino Uno** (or Nano) and the correct **Port**.
3. Click **Upload**.
4. Optional check: open the Serial Monitor at **38400 baud**, line ending **Newline**. You see `EVT READY 3.0`. Type `HELP`. Close the Serial Monitor before you start the web page.

Bluetooth is **off** by default. To use it, connect the module to D4/D3, then set `#define USE_BLUETOOTH 1`.
If your HC-05 uses 9600 baud (factory setting), set `BT_BAUD = 9600`.
If your phone app does not send a newline, set `BT_NO_NEWLINE_MS 100`.

The web page checks the firmware version. If it shows "Firmware ... found, version 3.x is needed", upload this sketch again.

## 2. Start the web page

```
cd /d E:\iot
npm install
npm start
```

Open <http://localhost:3000>, select the COM port, click **Connect**. Wait for the green **Ready** status.

## 3. Use it

- **Manual**: turn on a motor with its switch, then move the slider. **All motors on**, **Home** and **Speed** are in the top bar. **STOP** stops a sequence or a test at once.
- **Sequence (repeat actions)**: move the arm, click **+ Save position**. Do this for each step. Set the wait time for each step. Set **Repeat** (0 = forever) and click **Play**. **Go** moves the arm to one step.
- **Save to Arduino**: writes the sequence to the Arduino memory (EEPROM, max 30 steps). Choose **At power-up: Play once / Loop forever** to play it without the PC. **Load from Arduino** reads it back.
- **Motor test**: **Test all** moves each motor 30° left and right, one after the other. The servos do not send feedback, so look at the arm and click ✓ or ✕ for each motor.
- **Arduino messages**: shows all replies. You can type any command (see below).

## Why the arm is predictable now

- Each command has an id (`#12 B90`), and the Arduino sends exactly one reply with the same id (`#12 OK B90`).
- The server sends one command at a time, so the Arduino input buffer can never overflow and commands never mix.
- When you drag a slider fast, only the newest angle waits in the queue.
- Lines with bad characters, lines that are too long, and lines without a newline are rejected. Nothing moves.
- There are no single-letter commands, so noise cannot start a movement.
- STOP (or the **Esc** key) cancels all waiting commands and is sent first.
- The page shows the real state from the Arduino. All open tabs show the same state.
- The EEPROM data has a CRC check. If the data is damaged, the Arduino does not play it.

## Commands

| Command | Action |
|---|---|
| `STB SPB STS SPS STE SPE STP SPP STR SPR STG SPG` | motor on / off (Base, Shoulder, Elbow, Pitch, Roll, Gripper) |
| `STA` / `SPA` | all motors on / off |
| `B90 S90 E90 WP90 WR90 G90` | move to angle |
| `BL BR SU SD EU ED PL PR PS RL RR RS` | step moves |
| `M1 M2 M3 M4` | gripper open / close / middle / 0° |
| `HOME` `STOP` `POS` `SPD 1-10` `HELP` | general |
| `VER` | firmware version |
| `SEQCLR` `SEQADD b s e p r g wait` `REC [wait]` | build a sequence (255 = joint not used) |
| `SEQPLAY [n]` | play n times (0 = forever) |
| `SEQSAVE` `SEQLOAD` `SEQLIST` `SEQAUTO 0/1/2` | EEPROM save / load / list / power-up mode |
| `TEST` or `TEST B/S/E/WP/WR/G` | motor test |

## Wiring

Base D6, Shoulder D7, Elbow D8, Wrist roll D9, Wrist pitch D10, Gripper D13.
Bluetooth module TX -> D4, RX -> D3.

**Caution:** give the servos their own 5-6 V supply and connect its GND to the Arduino GND.
