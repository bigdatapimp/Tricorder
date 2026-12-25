# Tricorder

A compact handheld device based on the Arduino Nano 33 BLE Sense Rev2, inspired by the Tricorder from the Star Trek franchise.
It uses the board's on-board sensors, plus GPS, IR, a Meshtastic radio link and a companion Android app, to gather a range of data.

By: Tony Dillberg

## What's in this repository

| Folder | Contents |
|---|---|
| [`firmware/Tricorder/`](firmware/Tricorder) | The current firmware (Arduino sketch). Open `Tricorder.ino` in the Arduino IDE. |
| [`app/`](app) | The companion Android app (Android Studio project, Kotlin / Jetpack Compose). |
| [`docs/User_Manual.md`](docs/User_Manual.md) | **User manual**: how to use every screen, the app, calibration and troubleshooting. Also as a [PDF](docs/Tricorder-User-Manual-v0.8.pdf). |
| [`docs/`](docs) | The Bluetooth protocol between the Tricorder and the app, data-log setup, and screen previews. |
| [`hardware/pcb/`](hardware/pcb) | KiCad schematic and PCB, Gerbers and BOM. |
| [`hardware/cad/`](hardware/cad) | 3D models of the parts and the case. |
| [`archive/firmware/`](archive/firmware) | Older firmware versions, kept for reference. |
| [`CHANGELOG.md`](CHANGELOG.md) | What changed in each version, and known issues. |

Older versions are also available from the repository's **Tags / Releases** (for example `v0.7`, `v0.8`).

## Building the firmware

1. In the Arduino IDE, install the **Arduino Mbed OS Nano Boards** core and select **Arduino Nano 33 BLE**.
2. Install these libraries from the Library Manager:
   - Adafruit GFX Library
   - Adafruit SSD1306
   - Adafruit SSD1331 OLED Driver Library for Arduino
   - ArduinoBLE
   - Arduino_BMI270_BMM150
   - Arduino_HS300x
   - Arduino_LPS22HB
   - IRremote
   - Time (TimeLib, by Michael Margolis)
   - Timezone (by Jack Christensen)
   - TinyGPSPlus
   - Adafruit NeoPixel **1.13.0** (for the LED strip; versions 1.14 and later have a known problem on the Nano 33 BLE)
3. Open `firmware/Tricorder/Tricorder.ino`. The other `.ino` files in that folder open as tabs and are compiled together.
4. Upload. The firmware version is set by `FWver` in `Tricorder.ino`.

## Main pin assignments

| Function | Pin |
|---|---|
| Buttons (resistor ladder) | A7 |
| Battery voltage (10k / 10k divider) | A0 |
| GPS | Serial1 (RX / TX) |
| Meshtastic node link (UART, 9600 baud) | D4 TX, D5 RX |
| Beeper | D6 |
| IR send / receive | D3 / D2 |
| Colour OLED (SSD1331, SPI) | CS D10, DC D9, RST D8 |
| Mono OLED (SSD1306, I2C 0x3C) | SDA / SCL |
| LED strip (WS2812B, NeoPixel library 1.13.0) | A2 |
| UV LED (planned) | D7 |

Full diagram and details: [docs/Pin_Map.md](docs/Pin_Map.md).

## Building the app

Open the `app/` folder in Android Studio and let Gradle sync. Android Studio creates `local.properties` (your SDK location) itself; it is not stored in the repository.

## License

There is no license to use this code. I would appreciate a mention if used in your own projects or if you choose to follow the build.
