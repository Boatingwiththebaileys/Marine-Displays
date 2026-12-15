ESP32 customisable 7" display with NMEA2000, NMEA0183, and I2C sensor input 
------------------------------

This display is based on the [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm) 800×480 capacitive touch display, ESP32-S3 (N16R8: 16MB flash, 8MB PSRAM) with onboard CAN, RS485 and I2C headers. 

It features:
- everything the [4" NMEA display](https://github.com/Boatingwiththebaileys/Marine-Displays/tree/main/ESP32-S3_Square_Display-NMEA) has that's compatible with the 7" hardware 
- new displays
- new data sources
- improved settings and configuration
- some other fixes (see below)

Differences from the 4 inch board:
- **no buzzer** so alarms make no sound. Instead a red banner flashes over every screen, and the screen comes back on if it has timed out.
- **backlight** is on/off only (no dimming).
- **no real-time clock** so time comes from Signal K / NMEA 2000 and is only kept while the display is powered.
- **no onboard motion sensor** so an [I2C 9-degree-of-freedom IMU](https://www.adafruit.com/product/4554) is integrated as an example.

## Differences

### New Displays

- **Navigation** — an aircraft-style instrument page.
- **Dial Gauges** — general-purpose round gauges, one or two side by side.
- **Hex (6) and Octo (8) value screens** — new displays for six or eight data fields. 
- **Graph screen** — rebuilt with separate left and right value axes with their own scales

**Navigation Display**

![Navigation Display](navigation-display.jpg)

**Dial Gauge Display**

![Dial Gauge Display](dial-gauge-display.jpg)

### New Data sources

- **Data Setup page** — a new web page to configure NMEA 2000, NMEA 0183 and I2C source settings
- **NMEA 2000** — added synthetic data for demonstration 
- **One device per value** — two GPSs or two depth sounders no longer take turns on the same value. The **Data Sources** page (`/sources`) lists which device and instance each NMEA 2000 value comes from, and any others sending it.
- **Second tank, battery and engine** — instance 1 now has its own fields for fuel, water and waste tanks, battery charge and temperature, and engine 2's boost, trim, load, torque, exhaust and gearbox.
- **NMEA 0183** — added a new NMEA0183 data source accepting 29 sentence types from the onboard RS485 interface (UART1, RX GPIO15, TX GPIO16). Note this expects differential signal (i.e. NMEA0183 over RS422)
- **Sensor port for a small GPS** — a second NMEA0183 input on the Sensor AD connector (UART2, RX GPIO6, 3.3 V serial), read at the same time as the RS485 interface
- **Water speed calibration** — corrects the NMEA0183 speed through water with a curve you draw, or one worked out automatically from runs in opposite directions against GPS
- **ICM-20948 motion sensor** — a [9-degree-of-freedom IMU from Adafruit](https://www.adafruit.com/product/4554) is added on the touch screen's I2C bus as a demo sensor. Madgwick sensor fusion gives heading, pitch, roll and rate of turn, and includes level and compass calibration pages.
- **Demonstration data for every source** — a simulated twin-engine boat feeds synthetic NMEA 2000, NMEA 0183 and I2C for setup and testing. 

### Settings and configuration

- **Backup page** (`/backup`) — a new web page is added to save settings to/from a JSON file
- **Field choices show what's arriving** — fields the display has received are listed first with a ✓, and a line under each choice says whether it's arriving now (green), or not heard yet or stopped (amber).
- **No data is shown as no data** — when a field stops arriving its gauge needle hides and its value shows `--`, after the time set by *No data after* on Device Setup (2 minutes unless changed). Compass, attitude, wind and dials do so after 5 seconds. A needle no longer rests at a made-up value when nothing has ever been received.
- **Field display** — every field now has user-settings for the display label, and decimal places
- **Two-column Settings screen** — settings on the left, calibrations (level, compass, water speed) on the right, each with a light: green is calibrated, amber is calibrated but worth checking (switched off, a fair or poor compass fit, or a single speed point), red is not calibrated, and grey means there's no sensor or data yet
- **Rotate 180°** — added to the Device Settings page for upside-down mounting
- **Settings are harmonized** — Screen settings saved to the SD card are copied to NVS once the settings page closes, so the display boots with the right settings even without the card.
- **Display throughput** — is optimised to the larger display, allowing for limitations on bandwidth when streaming the frame buffer from PSRAM.

### Fixes

- **Anchor alarm** — works from any screen and after a restart, warns if the GPS stops, and ignores stray GPS fixes.
- **AIS** — keeps the nearest 50 vessels and drops those not heard from for 10 minutes.
- **AIS range buttons** — + and - on the AIS screen change its range, which is saved once you leave the screen. Every vessel on the radar is named, or the nearest 10 when there are more.
- **Anchor screen** — *Drop Here* turns into *Anchor Set*; tap that twice to lift the anchor. The arrows move the anchor to a flashing new spot, which the tick places; left alone for 10 seconds, it stays where it was. The track is recorded while the anchor is set, whichever screen is up, and has a button to clear it. The alarm circle is a little smaller, so a boat that has dragged out of it stays in view.
- **AIS and anchor redraw only what moved** — at most twice a second, and nothing when nothing has changed. They used to redraw the whole radar or map each time.
- **Low and high alarms** — limits, gauge zones and dial sectors with their alarm enabled now show on the same flashing banner, whichever screen is up. Tap the banner to dismiss one until the value has been back inside its limit for 30 seconds. Note that this board has no buzzer so the buzzer settings are gone. Limits and dial sectors are in the units the screen shows; gauge zones are in the field's raw units (such as kelvin), like the gauge's calibration values, and the settings page says which.
- **Number screen** — no longer loses its unit and label when the same field is also chosen for a gauge.
- **WiFi** — rejoins by itself if the connection drops, such as when the router restarts.
- **Saving Network Setup** — no longer blanks the Signal K server.
- **USB uploads no longer overwrite part of NVS** — the Arduino framework writes `boot_app0.bin` at 0xe000, which is inside NVS with these partition tables. The same fix for the other five displays is offered upstream as a separate pull request.
- **Removed unused code** — cleaned up the Waveshare demo panel, battery and WiFi-test drivers, and the QMI8658 IMU driver (the 7" board has no QMI8658).

## Build and upload instructions

1. Install PlatformIO and required toolchains.
2. Set the board's **UART selection** switch to **UART1** and connect the USB-C port marked **UART** (not the one marked USB). The USB port shares its pins with CAN, so it switches off when the firmware starts NMEA 2000.
3. Set `upload_port` / `monitor_port` in `platformio.ini` to that port's COM port.
4. Open this folder and run `pio run`, then `pio run --target upload`.

`pio run --target upload` writes the bootloader and partition table as well as the app, so a board straight from Waveshare needs nothing extra. (An upload with `--target nobuild` writes only the app, and a new board then restarts endlessly until a full upload is done.)

## Connecting to WiFi

On first boot, the display creates an SSID called ESP32-7inchDisplay with the password: 12345678 — Browse to 192.168.4.1 to configure your display. 

## Connecting to NMEA0183

The [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm) has an onboard RS485 interface (UART1, RX GPIO15, TX GPIO16) thats compatible with an NMEA0183 differential signal (i.e. NMEA0183 over RS422)

> [!WARNING]
> **Add external isolation between the [Waveshare ESP32-S3-Touch-LCD-7](https://www.waveshare.com/esp32-s3-touch-lcd-7.htm) and your NMEA0183 source.** Connecting the display straight to a boat's NMEA 0183 source risks ground loops or damage if there is any voltage offset between your display's power supply and your marine electronics.

### How to isolate NMEA0183

You can either put an isolated RS-422/RS-485 repeater (or an opto-isolated NMEA 0183 buffer with an RS-422 output) between the boat's NMEA wiring and the board's RS485 terminals (UART1; a module with a TTL output won't work there), or isolate the board's 5 V power supply using an isolated DC-DC converter so the entire display floats relative to the boat's ground.

### Termination jumper

If you're only listening to NMEA 0183 at standard 4800 baud (or 38400 baud for AIS), set the onboard RS-485 termination jumper to NC (disconnected) unless your board sits at the physical end of a long high-speed bus that requires 120 Ω termination.

## Connecting a GPS module to the Sensor port

The display can read a second NMEA0183 stream from a small GPS module wired to the 3-pin **Sensor AD** connector, at the same time as the RS485 interface:

| Sensor AD pin | GPS module |
| --- | --- |
| 1 - 3V3 | Power (module must run from 3.3 V) |
| 2 - GND | GND |
| 3 - AD (GPIO6) | TX |

Turn it on under **Data Setup > NMEA 0183 > Sensor port** and pick the module's baud rate (usually 9600). The traffic window marks its sentences with `[Sensor]`, and the RS485 interface's with `[Serial]`.

The Sensor port only fills in the sentence types the RS485 interface isn't sending, so two GPSs don't take turns on the same value. If RS485 stops sending a type for 10 seconds, the Sensor port's is used until it comes back.

> [!WARNING]
> **Only connect 3.3 V serial (TTL) here.** The AD pin goes straight to the ESP32-S3 with no protection, so a 5 V, RS232 or boat NMEA0183 signal can destroy the display.

## Calibrating speed through water

A paddlewheel's error changes with speed. The display can correct the speed through water it gets from NMEA0183 (VHW and VBW sentences) with a curve of up to 10 points, each pairing a sensor speed with the actual speed. Water speed from NMEA2000 isn't changed.

Open it from **Data Setup > NMEA 0183 > Water Speed Calibration**, or **Calibrate speed** on the display's Settings screen. Add points by tapping the graph, drag them to move them, then press **Save**.

To have it worked out for you, press **Auto calibrate** and follow the steps:

1. In open water, steer a steady compass heading and hold a speed until it's recorded (about 15 seconds). Repeat at 4 or 5 speeds, then press **Turn round**.
2. Steer the opposite compass heading and hold the same speeds again. The graph shows which are still to do.
3. Check the new curve and press **Save**.

It needs a GPS position fix. Comparing the two directions cancels out a steady current, so it works best near slack water, when the current isn't changing. Steer by the compass, not the GPS course: with a current from the side, opposite GPS courses aren't opposite headings.

With **Serial port** set to Demonstration, the simulated boat sails the runs by itself, so you can see how it works at the dock. Don't save the result: it's for the simulated sensor.

## Connecting to NMEA2000

To use it on the NMEA2k network, connect the CAN H/L terminals to your network and the display should show your data. 

> [!WARNING] 
> Make sure the device is powered from the same source as the N2K network, and remember termination (the board has a CAN terminal resistor switch). **Do so at your own risk**.

## Loading icons and backgrounds

[Use this converter](https://boatingwiththebaileys.github.io/Marine-Displays/convert.html) - the screen layout is 800x480, so make your background images this size. Use 70x70 for icons.

Save them on the SD card in a folder called `/assets`.
