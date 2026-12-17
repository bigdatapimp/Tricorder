# Tricorder user manual

Firmware v0.8 · By Tony Dillberg · Updated Dec 16, 2026

## Overview

The Tricorder is a handheld field instrument built around an Arduino Nano 33 BLE Sense Rev 2. It measures its surroundings with the board’s own sensors plus GPS and infrared, shows the results on two small screens, and talks to an Android companion app over Bluetooth and to a Meshtastic radio network over LoRa. This manual covers firmware v0.8.

### What it can do

| Menu | Functions |
| --- | --- |
| Geological (GEO) | Metal detector, EMF meter, GPS navigation and compass, seismometer, waypoints, GPS survey |
| Environmental (ENV) | Temperature, humidity, dew point and pressure, sound level (dB) meter, audio spectrum analyzer, light meter |
| Communications (COMMS) | Bluetooth link to the phone app, IR remote send and receive, Bluetooth device scanner, Meshtastic mesh messaging |
| Utility (UTIL) | Shot timer, stopwatch, countdown timer, proximity meter |
| System (SYS) | Battery, system info, time zone, compass declination, reboot |

### Hardware at a glance

| Part | What it does |
| --- | --- |
| Arduino Nano 33 BLE Sense Rev 2 | Main processor and Bluetooth radio. Built-in sensors: temperature and humidity (HS3003), barometric pressure (LPS22HB), accelerometer, gyro and magnetometer (BMI270 + BMM150), light, colour and proximity (APDS-9960), digital microphone |
| Mono OLED, 128 x 64 (screen 1) | Yellow header strip with a blue area below. Shows menus as lists and each tool’s detailed numbers |
| Colour OLED, 96 x 64 (screen 2) | LCARS-style colour display: big readings, bar graphs, the compass, and the GPS clock in the menus |
| GPS module | Position, altitude, speed, and the time for the clock |
| IR LED and IR receiver | Sends and learns TV-style remote codes |
| Beeper | Startup tune, alerts and timer beeps |
| Five-button pad | Up, Down, Left, Right and Enter |
| 18650 Li-ion cell with charger board | Power |
| Seeed XIAO ESP32-S3 with Wio-SX1262 | Meshtastic LoRa mesh node, linked to the Nano by a serial cable |

The Android app mirrors most screens, logs data to a file, records audio from the Tricorder’s microphone, and can drive the Tricorder as a remote control.

## Getting started

Turn the Tricorder on with its power switch; it is ready in about five seconds and opens on the main menu.

### Power and charging

- The Tricorder runs from one 18650 Li-ion cell. The power switch disconnects the cell from both the Nano and the mesh node.
- Charge the cell through the USB-C charge port on the left side of the case. The charge light shows through that port’s opening. The battery screen (SYS > BATTERY) reads 0 % at 3.35 V and 100 % at 4.25 V.
- You can leave the Tricorder switched on and use it while it charges. The charger never puts out more than 4.26 V, which is safe for the electronics. Either USB port also powers both boards: plugging in the mesh node’s USB-C powers the Nano, and plugging in the Nano’s Micro USB powers the mesh node.
- Two more USB ports are for updates: the Nano’s Micro USB (below the charge port, for uploading firmware) and the mesh node’s USB-C (below the door hinge, for Meshtastic setup and updates).

> **Caution:** While the charger is plugged in and the power switch is on, do not plug in the Nano’s Micro USB or the XIAO’s USB-C. Switch the Tricorder off first, or unplug the charger.

### What happens at startup

1. The colour screen shows the splash with the firmware version, and the mono screen shows TRICORDER, POWERING ON and a filling bar for about 3.5 seconds.
2. The beeper plays the startup tune.
3. The metal detector measures its baseline. Keep the Tricorder away from metal for these few seconds, or the metal detector will read wrong until you recalibrate it.
4. The main menu opens.

The GPS needs a clear view of the sky to get its first fix. Until it has one, the clock in the menus and every GPS reading stay blank.

### The two screens

| Screen | In the menus | In a tool |
| --- | --- | --- |
| Mono OLED (screen 1, 128 x 64) | The full list of the menu, with the selected item as a solid block | Detailed numbers, history graphs, coordinates, button hints |
| Colour OLED (screen 2, 96 x 64) | The selected item as a large block, a strip showing its place in the list, and the GPS clock: UTC, local time with its zone label, and the date | The main reading in big digits, coloured bar graphs, the compass, the seismograph |

### Settings that are remembered

These survive power-off: the time zone, the compass declination, the waypoint list and the active waypoint, cloned IR remote codes, the vehicle compass offset, and the light meter calibration. The hand compass calibration, the dB meter offset and mesh messages do not. Units chosen inside a tool (feet or metres, °F or °C, and so on) return to their defaults after a restart.

## Buttons and navigation

Five buttons run everything: **Up**, **Down**, **Left**, **Right** and **Enter**. Hold **Left** for one second to leave any tool and go back one level.

### Short and long presses

- A **short press** is a tap. It counts when you let go.
- A **long press** is a hold of one second. It counts while you are still holding and only fires once, so you can let go at any time afterwards.
- In this manual, “long Right” means hold Right for one second.

### In the menus

| Button | Action |
| --- | --- |
| Up / Down | Move the selection |
| Enter | Open the selected menu or tool |
| Long Left | Back to the main menu (from a submenu) |

### Inside a tool

Each tool uses the buttons its own way; the sections below list them. Two rules hold everywhere:

- **Long Left** leaves the tool and returns to its menu.
- When the phone app has remote control switched on, buttons pressed in the app act exactly like the real ones.

### Menu map

| Main menu | Items, top to bottom |
| --- | --- |
| GEO | Metal detector, EMF meter, Navigation, Seismometer, Waypoints, Survey |
| ENV | Atmospheric, dB meter, Spectrum, Light meter |
| COMMS | Bluetooth, IR send, IR receive, BT scan, Mesh |
| UTIL | Shot timer, Stopwatch, Countdown, Proximity |
| SYS | Battery, System info, Time zone, Declination, Reboot |

## Geological menu (GEO)

The GEO tools use the magnetometer, accelerometer and GPS: finding metal, reading magnetic fields, finding your way, and measuring positions and vibration.

### Metal detector

Shows how far the magnetic field has moved from the baseline taken at startup. The colour screen has the deviation in big digits, a 20-segment bar (10 µT per segment, 0 to 200 µT) that turns red past 20 µT, and METAL DETECTED or NO METAL.

| Button | Action |
| --- | --- |
| Long Enter | Recalibrate the baseline (about ten seconds; keep away from metal) |
| Long Left | Exit |

It senses steel and iron (magnetic metals) a few centimetres away. Sensitivity is a known issue.

### EMF meter

Shows the total magnetic field strength in µT, with a 20-segment bar from 0 to 200 µT and a note of the Earth’s normal field range. Readings well above the Earth’s field mean a magnet, motor or strong current nearby. Long Left exits.

### Navigation

A tilt-compensated compass with GPS readout. The colour screen shows the heading in degrees and as a compass point, a compass ring with the needle, the GPS speed, and LVL (level, green) or TLT (tilted, amber). The heading is true north: the magnetic heading plus the declination set in SYS > DECLINATION. Hold the Tricorder level for the best heading.

The mono screen shows position, GPS altitude and barometric altitude in the chosen format.

| Button | Action |
| --- | --- |
| Long Right | Position format: decimal degrees, degrees-minutes-seconds, MGRS, and WPT while a waypoint is active |
| Long Up | Speed unit: mph, km/h, knots |
| Long Down | Feet or metres |
| Enter | Switch compass calibration between HAND and VEHICLE |
| Long Enter | Calibrate the active compass mode |
| Long Left | Exit |

**Calibrating the compass (HAND).** Hold Enter, then slowly tumble the Tricorder in every direction, figure-8 style, for 15 seconds while the screen counts down. Do this away from metal, after a battery change, or whenever the heading looks wrong. The hand calibration is not kept after power-off, so repeat it after each restart.

**Calibrating for a vehicle (VEHICLE).** A car’s steel body bends the field and moves with the car, so tap Enter to switch to VEHICLE (the title shows NAV-VEH). Put the Tricorder where it normally rides, hold Enter, and drive a slow figure-8 in an open parking lot, turning both ways. Do the HAND calibration first. The vehicle offset is saved. Driving accuracy is still being tested.

### Seismometer

A sensitive vibration meter. It shows a nearby footstep, a passing truck or an earthquake strong enough to feel; it is not a scientific seismometer. The colour screen draws a sweeping seismograph; the mono screen shows shaking now, the strongest shake since reset, the noise floor and the event count, in mg (thousandths of a g).

An **event** is a moment of shaking more than 5 times the background noise (and above 5 mg). The background level adapts slowly, so a running engine or fan does not count.

| Button | Action |
| --- | --- |
| Up / Down | More / less sensitive (full scale 2 to 500 mg) |
| Right | Reset the strongest shake and the event count |
| Long Enter | Settle again after moving it |
| Long Left | Exit |

Set it on a firm surface and leave it still. It measures in the background on every screen, so the phone’s data log always has a vibration level.

### Waypoints

Stores up to 30 positions and guides you to any of them. The list is saved through power-off.

The list starts with **+ SAVE HERE** (store the current GPS position as WP01, WP02 and so on) and **+ ENTER COORDS** (type a position). While guiding, **– STOP NAV** appears. Each saved waypoint shows its distance and direction from you; an arrow marks the one being guided to. Enter on a waypoint offers GO TO, INFO and DELETE.

| Button | Action |
| --- | --- |
| Up / Down | Move |
| Enter | Choose |
| Left | Back one step |
| Long Left | Leave |

**Typing a position.** Up and Down change the character under the cursor, Left and Right move the cursor, Enter stores it. The editor starts from where you are, so a nearby point needs only a few changes. Decimal degrees look like N 36.12345 / W 086.78901 (about 1 m). MGRS looks like 16S EG 12345 67890; a reference that cannot exist is refused.

**Guidance.** GO TO opens Navigation on its WPT page: the waypoint’s name, distance, true bearing, how far to turn left or right, and a time estimate from your speed. A green dot on the colour compass ring marks the waypoint; turn until the needle points at it. Within 10 m it beeps once and shows ARRIVED.

### Survey

Measures one point, or the distance and bearing between two points, by averaging GPS fixes.

1. Set the Tricorder on the point and open SURVEY. Up and Down choose 30, 60 or 90 seconds.
2. Press Enter. Fixes are averaged once a second; weak fixes (few satellites, poor HDOP, sudden jumps) are left out and the screen shows WEAK FIX. At the end it shows POINT 1: position, altitude and the SPREAD of the fixes.
3. Move to the second point and press Enter to measure it, or Left to stop with just point 1. Left during a collection cancels it.
4. After point 2 the screen shows the straight-line DISTANCE and the bearing from point 1 to point 2, true and magnetic. Right steps through LINE, P1 and P2.

Long Right changes the position format and Down switches feet or metres (both shared with Navigation). Long Left leaves.

**Accuracy.** Expect the real position error to be two or three times the SPREAD shown, and altitude to be off by 5 to 10 m. Distance and bearing between two nearby points are better than either position, because most of the GPS drift is the same at both.

## Environmental menu (ENV)

The ENV tools read the air, sound and light around you.

### Atmospheric

The colour screen shows temperature, dew point and barometric pressure, each with a blue-to-red bar. The mono screen shows humidity as a bar and a weather icon (sun, sun behind cloud, or a cloud getting darker) worked out from humidity, how close the dew point is to the air temperature, and how low the pressure is. Readings update every two seconds.

| Button | Action |
| --- | --- |
| Long Right | °F or °C |
| Long Down | inHg or kPa |
| Long Left | Exit |

Pressure is shown corrected to sea level, like an airport’s altimeter setting, so you can compare it with a weather report. The correction uses a fixed home elevation of 206 m (675 ft) set in the firmware, so the number is off when you are far above or below that. The board warms itself a little, so the temperature can read a few degrees high, more so in a closed case.

### dB meter

A sound level meter. The colour screen shows the level in big digits, an 18-segment bar (5 dB each) that is green, amber from 70 dB and red from 85 dB (a common hearing-protection limit), with Max and Leq (average since reset). The mono screen shows a history graph and Pk (the loudest single sample). CLIP means the sound is too loud for the microphone and the reading is low.

| Button | Action |
| --- | --- |
| Up | A-weighting (dBA, how loud it sounds to a person) or flat (dB) |
| Down | Fast (1/8 s) or Slow (1 s) response |
| Right | Reset Max, Leq and Pk |
| Long Up / Long Down | Calibration offset +1 / –1 dB |
| Long Left | Exit |

**Calibrating.** Hold a trusted meter or phone app next to the Tricorder, play a steady sound, set both to A-weighting and Fast, and use Long Up / Long Down until they agree. The offset is lost at power-off.

### Spectrum

An audio spectrum analyzer: 16 bars from 62 Hz to 8 kHz on the colour screen, with peak markers that fall slowly. The mono screen shows the loudest frequency, its level and the display gain. Up and Down change the display gain in 5 dB steps; Long Left exits. Each bar is the level in one band, so it reads lower than the dB meter’s overall level.

### Light meter

Measures ambient light in lux or foot-candles, and the colour temperature of white light in kelvin, with the sensor window on top of the Nano. It picks its own range, from a dark room to direct sun.

| Button | Action |
| --- | --- |
| Enter | Hold or release the reading |
| Right | Lux or foot-candles |
| Left | Reset MIN and MAX |
| Long Right | Choose what Up and Down adjust: LUX (brightness factor), K OFS or K SLP (colour temperature) |
| Up / Down | Adjust that setting (tap for fine, hold for coarse) |
| Long Enter | Put the chosen setting back to its starting value |
| Long Left | Leave |

**Accuracy.** Expect it to be within about 1.5 times a real lux meter on daylight and white lights, and further off on coloured or very warm light. Light from the side reads low. For a better match, compare with a reference meter and adjust LUX until they agree; the factor is saved and shown as CAL x1.00 on screen. Colour temperature only means something for white light. To calibrate it, set an adjustable lamp to about 4000 K and adjust K OFS, then set it near one end (3100 or 5200 K) and adjust K SLP.

## Communications menu (COMMS)

The COMMS tools link the Tricorder to your phone, to TV-style remotes, to nearby Bluetooth devices and to a Meshtastic radio network.

### Bluetooth

Bluetooth is **off every time the Tricorder starts**, on purpose: while it is on, anyone nearby with a Bluetooth app could connect and read your GPS position.

| Button | Action |
| --- | --- |
| Enter | Turn Bluetooth on or off |
| Right | Turn remote control on or off (only while Bluetooth is on) |
| Long Left | Leave; Bluetooth keeps running in the background |

With Bluetooth on, the Tricorder advertises as “Tricorder” and the app can connect. It keeps sending data while you use other tools. **Remote control** lets the app press buttons, open tools, send IR codes, set the time zone and declination, stream the microphone and reboot. It is also off at every start and switches off with Bluetooth. Even with it on, the app cannot open the Reboot, Time Zone, Declination or Bluetooth screens with button presses.

### IR send

A universal remote with 17 buttons: PWR, VOL+, VOL–, OK, BACK, EXIT, the four arrows, Amazon, YouTube, Eject, Play, Stop, Pause and Menu. The built-in codes fit the original TV (NEC protocol); Eject through Menu have no built-in code until you clone a remote. A button with no code is dimmed and sends nothing.

| Button | Action |
| --- | --- |
| Up / Down | Move one button |
| Left / Right | Jump a column |
| Enter | Send the selected code |
| Long Left | Exit |

Point the IR LED at the device. Range depends on the LED and the case window.

### IR receive

Two options, chosen with Up and Down and opened with Enter:

- **Clone remote** asks for the 17 buttons one at a time. Point your remote at the Tricorder’s IR receiver and press the button it names. Right skips a button, Up goes back one, Left cancels (it asks first). When the last button is done, the new set replaces the codes IR send uses, and it is saved through power-off. Any remote works: NEC, Samsung and Sony are recognised, and anything else is copied exactly as received.
- **Receive IR data** shows what the receiver sees: protocol, value and number of pulses.

On the IR receive menu, Long Down returns to the built-in codes (it asks first). Long Left leaves. Clone with Bluetooth off for the most reliable capture.

### BT scan

Lists the Bluetooth devices around you (phones, watches, earbuds, trackers, beacons), strongest signal first. A device not heard for 20 seconds drops off.

| Button | Action |
| --- | --- |
| Up / Down | Move through the list |
| Enter | Track the selected device |
| Right | Clear the list (in Track: beeper on / off) |
| Up / Down in Track | Beep sooner / later |
| Left in Track | Back to the list |
| Long Left | Leave |

**Tracking** shows the signal strength as a big number and a bar, and the beeper ticks faster as you get closer: walk towards the beeps to find a hidden device. Signal strength (RSSI) runs from about –40 dBm (very close) to –90 dBm (far), and walls or your body change it by 10 dB or more, so use it for direction, not distance. Many phones and trackers hide their name and change their address every few minutes, so they may reappear as a “new” device. While this screen is open, the phone app cannot connect to the Tricorder.

### Mesh

Sends and receives short text messages over a Meshtastic LoRa network through the XIAO ESP32-S3 node inside the Tricorder. The Tricorder listens all the time on every screen; a new message gives two short beeps and the Mesh screen shows how many are unread. The last 8 messages are kept until power-off.

At power-on the Tricorder asks the node for its settings. Until that finishes (a few seconds, longer on a busy mesh) the screen says NODE LINK. Messages go out and come in on the node’s first secondary channel (channel 1).

| Where | Button | Action |
| --- | --- | --- |
| Home | Enter | Send a message |
| Home | Right | Read messages |
| Reading | Up / Down | Older / newer |
| Reading | Right | Next page of a long message |
| Reading | Left | Back |
| Send list | Up / Down, Enter | Choose and send |
| Typing | Up / Down | Change the letter |
| Typing | Right | Add the letter |
| Typing | Left | Delete the last letter (back out when empty) |
| Typing | Enter | Send |
| Anywhere | Long Left | Leave (cancels typing) |

The send list has eight ready messages (OK, NEED HELP, ALL CLEAR, AT THE POINT, ON MY WAY, RETURNING, CALL ME, WAIT), **MY POSITION** (with altitude, speed and course), **ATMO READING** (temperature, humidity, dew point and pressure) and **TYPE TEXT** (up to 60 characters). Sends are spaced at least 3 seconds apart.

**Node settings.** The node’s Serial module must be on, in PROTO mode, at 9600 baud, echo off, using its D6 (TX) and D7 (RX) pins. Set these once in the Meshtastic phone app.

## Utility menu (UTIL)

Timers and a proximity sensor.

### Shot timer

A range timer. After a short countdown it beeps, then records every loud sound (a shot, or a clap for dry-fire practice) with its time, the split since the previous one, and the total. It stores up to 99 shots a run and is accurate to about ±2 ms.

| Stage | Button | Action |
| --- | --- | --- |
| Setup | Up / Down | Countdown +/– 1 s (2 to 8 s) |
| Setup | Left / Right | Sensitivity – / + (1 to 8) |
| Setup | Enter | Start |
| Countdown | Left | Cancel |
| Timing | Enter | Stop and show results |
| Results | Up / Down | Scroll |
| Results | Enter | New run |
| Results | Left | Back to setup |
| Anywhere | Long Left | Exit |

In setup, a HIT! flash and the Pk% reading show whether a sound would count, so you can set the sensitivity before starting. Echoes and the start beep itself are ignored.

### Stopwatch

| Button | Action |
| --- | --- |
| Enter | Start / stop |
| Right | Lap (while running) |
| Down | Reset (while stopped) |
| Long Left | Exit (clears the stopwatch) |

The colour screen shows the running time, lap count and last lap; the mono screen lists the four most recent laps. It keeps up to 20 laps.

### Countdown

| Stage | Button | Action |
| --- | --- | --- |
| Setup | Left / Right | Select minutes or seconds |
| Setup | Up / Down | Change the selected field (up to 99 minutes) |
| Setup | Enter | Start |
| Running | Enter | Pause |
| Running | Left | Cancel |
| Paused | Enter | Resume |
| Paused | Left | Reset |
| Time up | Any short press | Stop the alarm |
| Anywhere | Long Left | Exit (cancels a running countdown) |

At zero the beeper sounds for 20 seconds and the board’s red LED blinks until you stop it. The last time you set is remembered until power-off.

### Proximity

Detects an object in front of the sensor window on top of the Nano, from about 10 cm down to touching. It beeps every 2 seconds when something is detected, faster as it gets closer, and a steady tone at touching. It shows how close the object is relative to the sensor’s range, not centimetres, because dark objects reflect less than light ones.

When the screen opens it measures the empty reading for about a second (KEEP CLEAR); keep the window clear.

| Button | Action |
| --- | --- |
| Up / Down | Sensitivity 1 (short range) to 5 (longest range) |
| Right | Measure the empty reading again |
| Enter | Sound on / off |
| Long Left | Leave |

## System menu (SYS)

Battery, diagnostics and the settings the other tools rely on.

### Battery

Shows the charge in percent with a bar (red up to 20 %, amber up to 40 %, green above), the cell voltage and a one-word verdict. The percentage is a straight line from 3.35 V (0 %) to 4.25 V (100 %), so treat it as a guide. Long Left exits.

### System info

Three pages; Up and Down change page, Long Left exits.

| Page | Shows |
| --- | --- |
| 1 Memory and uptime | Free memory, uptime, loop rate (how responsive the Tricorder is) |
| 2 GPS health | Satellites, HDOP, fix age, characters received and checksum failures from the GPS |
| 3 Device | Processor, RAM and flash sizes, unique chip ID, firmware build date |

Page 2 is the first place to look when the GPS seems dead: no characters received means a wiring or power problem, characters but no satellites means it needs a better view of the sky.

### Time zone

Picks the local time zone for the GPS clock, with automatic daylight saving. The US zones come first (Eastern, Central, Mountain, Arizona, Pacific, Alaska, Hawaii), then the rest of the world from west to east. The default is US Central.

| Button | Action |
| --- | --- |
| Up / Down | Move one zone |
| Left / Right | Jump 5 zones |
| Enter | Use this zone |
| Long Left | Exit |

The clock on the colour screen updates as you choose. The screen says Saved when the choice is stored through power-off.

### Declination

The angle between magnetic north and true north where you are. Navigation adds it to the compass so the heading is true north. East is positive, west negative; look up your value with the NOAA calculator at ngdc.noaa.gov/geomag/calculators. Middle Tennessee is about –3.5° (west).

| Button | Action |
| --- | --- |
| Up / Down | +/– 0.1° |
| Long Up / Long Down | +/– 1° |
| Enter | Use this value |
| Long Left | Exit (without Enter, the change is thrown away) |

The screen says SAVED when the value is stored through power-off.

### Reboot

Restarts the Tricorder after asking first. Enter reboots; Left cancels. The startup sequence runs again, including the metal detector baseline, so keep it away from metal.

## Companion app

The Tricorder app for Android (8.0 or newer) shows the Tricorder’s readings on a larger LCARS-style screen, records data and audio, and can operate the Tricorder remotely.

### Connecting

1. On the Tricorder, open COMMS > BLUETOOTH and press Enter to turn Bluetooth on.
2. In the app, allow the Bluetooth (and, for waypoints, location) permissions when asked.
3. Tap **Connect** and choose “Tricorder”. The header shows LINK ACTIVE.
4. To let the app press buttons and open tools, press Right on the Tricorder’s Bluetooth screen to switch remote control on.

If the link drops, the app shows RECONNECTING and tries again by itself; **Stop** ends that. Bluetooth on the Tricorder stays on while you use other tools, but is off again after every restart. The app cannot connect while BT SCAN is open on the Tricorder.

### Home screen and menus

The home screen shows the Tricorder’s battery, active screen, uptime, free memory and firmware version, and the same five categories as the Tricorder. **Return** goes back one screen.

| Category | App screens |
| --- | --- |
| Geological | Metal detector, EMF meter, Navigation, Seismometer, Waypoints, GPS survey |
| Environmental | Atmospheric, dB meter, Spectrum, Light meter, **Live audio** |
| Communications | Bluetooth, **Remote pad**, IR send, IR receive, Mesh |
| Utility | Shot timer, Stopwatch, Countdown, Proximity, **Data log** |
| System | System info, Time zone, Declination, Reboot |

Opening a screen in the app (with remote control on) opens the same tool on the Tricorder, which then sends its readings five times a second. App-only screens are in bold.

### What the app adds

- **Waypoints.** See the list, add a waypoint by decimal degrees, by MGRS, or at the phone’s own position, rename or delete one, and start or stop guidance. Names are up to 8 characters.
- **Mesh.** Read the Tricorder’s last 8 messages, tap a quick message, send your position or an atmospheric reading, or type a message on the phone keyboard.
- **IR send and IR receive.** Press any of the 17 remote buttons from the phone (unassigned ones are greyed out), clone a remote, or watch the raw IR data and save it to a file.
- **Time zone and Declination.** Set them from the phone; the Tricorder saves them as if set by hand.
- **Reboot.** Restarts the Tricorder after the app asks you to confirm.
- **Remote pad.** The five buttons, short or long, for any Tricorder screen. It cannot operate Reboot, Time Zone, Declination, Live audio or IR send, which have their own app screens.

### Data log

Records one row every 1, 2, 5, 10, 30, 60 or 300 seconds to a file on the phone, and keeps recording with the phone’s screen off (a notification shows while it runs). Each row holds the UTC time, position, altitude, speed, course, satellites, HDOP, fix age, temperature, humidity, pressure, battery, compass heading (while Navigation is open on the Tricorder) and the seismometer’s peak and average shaking.

Choose the interval and tap Start. Nothing is written while the link is down, and recording resumes by itself when it comes back. When you stop, save the recording as CSV (for a spreadsheet) or GPX (a track for mapping apps), or use Share CSV / Share GPX.

If recording stops when the phone’s screen is off, set the app’s battery use to Unrestricted (Settings > Apps > Tricorder > Battery); on Samsung phones also take it out of Sleeping apps.

### Live audio

Listens to the Tricorder’s microphone through the phone, with a short delay, and can record it to WAV files listed under Saved recordings (Share or Delete each). Pick a quality: 16, 8, 5.33 or 4 kHz. Higher quality needs more Bluetooth packets a second; if the screen says many packets are lost, choose a lower quality or move closer. The Tricorder shows LIVE AUDIO while streaming; pressing Left on it stops the stream.

## Calibration, care and troubleshooting

### Calibration checklist

| What | When | Where |
| --- | --- | --- |
| Compass (hand) | After every power-on, or when the heading looks wrong | GEO > NAVIGATION, long Enter, tumble for 15 s |
| Compass (vehicle) | Once per vehicle or mounting spot | GEO > NAVIGATION, Enter for VEHICLE, long Enter, slow figure-8 drive |
| Declination | When you travel far | SYS > DECLINATION |
| Metal detector baseline | When it reads metal with none nearby | GEO > METAL DETECTOR, long Enter |
| dB meter | Against a reference, after each power-on if needed | ENV > dB METER, long Up / long Down |
| Light meter | Once, against a reference meter | ENV > LIGHT METER, long Right then Up / Down |
| Proximity | Each time you open it (automatic) | UTIL > PROXIMITY, Right to repeat |

### Care

- Keep the sensor window on top of the Nano and the IR LED and receiver clear of dust and fingerprints.
- The barometer, humidity sensor and microphone need air: do not seal their openings in the case.
- Keep magnets and steel away from the compass; even a screwdriver nearby skews the heading.
- Charge the 18650 before it reaches 0 % on the battery screen, and do not leave it flat for long.

### Troubleshooting

| Problem | What to try |
| --- | --- |
| Clock and GPS readings are blank | Go outside with a clear view of the sky and wait a few minutes. Check SYS > SYSTEM INFO, page 2: no characters received means a GPS wiring or power fault. |
| Compass heading is wrong | Hold it level (LVL, not TLT). Recalibrate away from metal. Check the declination. In a car, use VEHICLE mode. |
| App cannot find the Tricorder | Turn Bluetooth on at COMMS > BLUETOOTH (it is off after every restart). Leave BT SCAN. |
| App connects but buttons do nothing | Switch remote control on: Right on the Bluetooth screen. |
| Mesh screen stays on NODE LINK | Check the node is powered, the serial cable is crossed (TX to RX), and the node’s Serial module is PROTO, 9600 baud. |
| No mesh messages arrive | Messages are only shown on the node’s channel 1; check other radios use the same channel name and key. |
| Metal detector reads metal with none near | Recalibrate with long Enter, away from metal. |
| IR send does nothing | Check the button is not dimmed (no code). Point straight at the device. Clone its remote if it is not the original TV. |
| Temperature reads high | The board warms itself, more in a closed case. Give it a minute out of a pocket. |
| Tricorder freezes | SYS > REBOOT, or switch it off and on. |

### Updating the firmware

1. Install the Arduino IDE with the **Arduino Mbed OS Nano Boards** core, and choose **Arduino Nano 33 BLE**.
2. Install the libraries listed in the repository’s README.
3. Open `firmware/Tricorder/Tricorder.ino` from the [Tricorder repository](https://github.com/bigdatapimp/Tricorder); the other files open as tabs.
4. Connect the Nano’s Micro USB port (left side, below the charge port) and upload. If the upload fails, double-tap the Nano’s reset button and try again.

After an update, check that the time zone, declination, waypoints and cloned IR codes are still set; they are kept in flash separately from the program.

### Specifications

| Item | Value |
| --- | --- |
| Firmware | v0.8 (Bluetooth protocol v19) |
| Processor | Nordic nRF52840, 64 MHz, 256 KB RAM, 1 MB flash (Arduino Nano 33 BLE Sense Rev 2) |
| Displays | 0.96 in mono OLED 128 x 64 (SSD1306), 0.96 in colour OLED 96 x 64 (SSD1331) |
| Sensors | HS3003 temperature and humidity, LPS22HB pressure, BMI270 + BMM150 motion and compass, APDS-9960 light, colour and proximity, MP34DT06 microphone |
| GPS | Serial NMEA, 9600 baud |
| Radios | Bluetooth Low Energy (Nano); LoRa via Meshtastic (XIAO ESP32-S3 with Wio-SX1262) |
| IR | 38 kHz LED on D3, receiver on D2 |
| Power | One 18650 Li-ion cell; 3.35 to 4.25 V shown as 0 to 100 % |
| Waypoints | Up to 30 |
| Mesh inbox | Last 8 messages |
