# Tricorder pin map

Arduino Nano 33 BLE Sense Rev2, firmware v0.8, plus the LED strip (tested Dec 18, 2026) and the planned UV LED. Seen from the top with USB at the top. Check the physical pin order against your board's silkscreen.

![Nano 33 BLE Sense pin map](images/pin_map.svg)

## Connections by function

| Function | Pins | Notes |
|---|---|---|
| Colour OLED (SSD1331) | D13 SCK, D11 MOSI, D10 CS, D9 DC, D8 RST | SPI at 8 MHz |
| Mono OLED (SSD1306) | A4 SDA, A5 SCL | I2C address 0x3C |
| GPS | D0 RX, D1 TX | Serial1, 9600 baud |
| Mesh node (XIAO ESP32-S3 + Wio-SX1262) | D4 TX, D5 RX | Second UART, 9600 baud, PROTO mode; 1 kΩ in each line; crosses to XIAO D7 (RX) / D6 (TX) |
| Buttons | A7 | Analog resistor ladder, internal pull-up |
| Battery sense | A0 | 10k / 10k divider on BAT_SW, ratio 2.0 |
| Beeper | D6 | `tone()` |
| IR send | D3 | High-drive output |
| IR receive | D2 | Demodulating receiver |
| LED strip (WS2812B) | A2 | 220 Ω in series; power from BAT_SW (J7/J8 on PDB v1.1); Adafruit NeoPixel **1.13.0** |
| UV LED (planned) | D7 | 22 Ω in series, direct drive in high-drive mode |
| Power | VIN, 3V3, GND | VIN from the switched battery rail (BAT_SW, J6 on the PDB) |

## Free pins

D12, A1, A3, A6 and AREF. D7 is set aside for the planned UV LED. Both hardware UARTs are in use (GPS and mesh).

## On the board (no header pins)

| Part | Device |
|---|---|
| IMU and compass | BMI270 + BMM150 |
| Pressure | LPS22HB |
| Temperature, humidity | HS3003 |
| Microphone | PDM |
| Light, colour, proximity | APDS-9960 (on Wire1) |
| RGB LED | LEDR, LEDG, LEDB |
