# Wireless glove and phone page

```
phone  --WebSocket--> arm ESP32 --serial--> Arduino --> servos
glove ESP32  --MQTT-->  arm ESP32
```

The arm ESP32 opens the Wi-Fi hotspot, serves the page and runs the MQTT broker. Internet is not necessary.

## Setup

1. Connect the parts: [arm_wiring.png](arm_wiring.png) and [glove_wiring.png](glove_wiring.png). `arm_wiring.png` also shows an older glove that used ESP-NOW and two sensors. Use it only for the arm.
2. In the Arduino IDE, install the **esp32** boards package and the **PicoMQTT** library.
3. In `firmware/ArmHotspot` and `firmware/GloveHotspot`, copy `wifi_config.example.h` to `wifi_config.h`. Set the same password in the two files.
4. Upload `ArmArduino.ino` to the Arduino. Disconnect the wire on D0 during the upload.
5. Upload `ArmHotspot.ino` to the arm ESP32. Disconnect the 5V wire on VIN while USB is connected.
6. Upload `GloveHotspot.ino` to the glove ESP32.

Upload the arm and the glove together when the `HandPacket` structure changes.

## Use

1. Join the hotspot with a phone and open <http://192.168.4.1>.
2. Push **Home** and wait until the arm stops.
3. Switch **Glove** on.
4. Hold your hand flat and push **BOOT** on the glove. Push it again to stop.

| Mode switch | Hand up/down | Hand left/right |
|---|---|---|
| Open | Shoulder | Elbow |
| Closed | Wrist pitch | Base |

| Glove LED | Meaning |
|---|---|
| Off | Not connected to the arm |
| On | Connected |
| Blinking | The glove is on in the page and its readings arrive |

The wrist roll motor is disabled: `DISABLED_JOINT` in `ArmLink.h`.

## Flex sensor

The flex sensor closes the gripper. It is off until you calibrate it:

1. Read the `flex` value in the Serial Monitor (115200 baud) with the finger straight, then bent. Set `USE_FLEX` to `true` first, because the value stays 0 without it.
2. Put the two values in `FLEX_OPEN_RAW` and `FLEX_CLOSED_RAW` in `GloveHotspot.ino`, and upload.

Keep the glove off in the page until the two values are correct.

## Calibration

1. Connect the Arduino to the computer and disconnect the wire on D0.
2. Run `npm run usb-panel -- --calibrate`, open <http://localhost:3002> and save the positions of each joint.
3. Run `npm run calibration:export` and upload `ArmHotspot.ino` again.
