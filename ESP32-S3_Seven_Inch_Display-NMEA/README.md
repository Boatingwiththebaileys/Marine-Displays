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
- **no buzzer** so alerts make no sound. Gauges use icon colours, and the anchor alarm flashes a red banner over every screen and turns the screen back on if it has timed out.
- **backlight** is on/off only (no dimming).
- **no real-time clock** so time comes from Signal K / NMEA 2000 and is only kept while the display is powered.
- **no onboard motion sensor** so an [I2C ICM90248 9-dof IMU](https://www.adafruit.com/product/4554) is integrated as an example.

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
- **NMEA 0183** — added a new NMEA0183 data source accepting 29 sentence types from the onboard RS485 interface (UART1, RX GPIO15, TX GPIO16). Note this expects differential signal (i.e. NMEA0183 over RS422)
- **ICM-20948 motion sensor** — A [9-degree-of-freedom IMU from Adafruit](https://www.adafruit.com/product/4554) is added on the touch screen's I2C bus as a demo sensor. Madgwick sensor fusion gives heading, pitch, roll and rate of turn, and includes level and compass calibration pages.
- **Demonstration data for every source** A simulated twin-engine boat feeds synthetic NMEA 2000, NMEA 0183 and I2C for setup and testing. 

### Settings and configuration

- **Backup page** (`/backup`) a new web page is added to save settings to/from a JSON file
- **Field choices show what's arriving** — fields the display has received are listed first with a ✓, and a line under each choice says whether it's arriving now (green), or not heard yet or stopped (amber).
- **No data is shown as no data** — when a field stops arriving its gauge needle hides and its value shows `--`, after the time set by *No data after* on Device Setup (2 minutes unless changed). Compass, attitude, wind and dials do so after 5 seconds. A needle no longer rests at a made-up value when nothing has ever been received.
- **Field display** — every field now has user-settings for the display label, and decimal places
- **Rotate 180°** — added to the Device Settings page for upside-down mounting
- **Settings are harmonized** — Screen settings saved to the SD card are copied to NVS once the settings page closes, so the display boots with the right settings even without the card.
- **Display throughput** — is optimised to the larger display, allowing for limitations on bandwidth when streaming the frame buffer from PSRAM.

### Fixes

- **Anchor alarm** — works from any screen and after a restart, warns if the GPS stops, and ignores stray GPS fixes.
- **AIS** — keeps the nearest 50 vessels (it stopped at the first 20 heard) and drops those not heard from for 10 minutes.
- **Number screen** — no longer loses its unit and label when the same field is also chosen for a gauge.
- **Saving Network Setup** — no longer blanks the Signal K server.
- **USB uploads no longer overwrite part of NVS** — The Arduino framework writes `boot_app0.bin` at 0xe000, which is inside NVS with these partition tables. The same fix for the other five displays is offered upstream as a separate pull request.
- **Removed unused code**: the Waveshare demo panel, battery and WiFi-test drivers, and the QMI8658 IMU driver (the 7" board has no QMI8658). Flash use fell by 13 KB.

## Build and upload instructions

1. Install PlatformIO and required toolchains.
2. Set the board's **UART selection** switch to **UART1** and connect the USB-C port marked **UART** (not the one marked USB). The USB port shares its pins with CAN, so it switches off when the firmware starts NMEA 2000.
3. Set `upload_port` / `monitor_port` in `platformio.ini` to that port's COM port.
4. Open this folder and run `pio run`, then `pio run --target upload`.

`pio run --target upload` writes the bootloader and partition table as well as the app, so a board straight from Waveshare needs nothing extra. (An upload with `--target nobuild` writes only the app, and a new board then restarts endlessly until a full upload is done.)

## Background images

Use an SD card for your icons and images. Store icons and PNGs (ideally monochrome images) so you can recolor them in the UI. Convert larger background images to `.bin` files. There is a conversion script in the project to help with this.

The screen layout is 800x480, so make your background images this size.

Use 70x70 for icons.

Save them on the SD card in a folder called `/assets`.

## Connecting to WiFi

On first boot, the display creates an SSID called ESP32-7inchDisplay with the password: 12345678 — Browse to 192.168.4.1 to configure your display. 

To use it on the NMEA2k network, connect the CAN H/L terminals to your network and the display should show your data. Make sure the device is powered from the same source as the N2K network, remember termination (the board has a CAN terminal resistor switch) and also placement of the display is important. Do so at your own risk.

## How to convert PNG backgrounds

This project uses raw RGB565 `.bin` background files on the SD card. The workflow we used is:

- Convert `*.png` to RGB565 `.bin` using `convert_png_to_rgb565.py` (or run `batch_convert.sh` which calls it for the assets).
- Copy the produced `.bin` files to the SD card `assets/` folder on the display.

Example (from project root):

```bash
# convert a single PNG to a .bin
python3 convert_png_to_rgb565.py assets/Rev_Counter.png assets/Rev_Counter.bin

# or run the batch helper (installs Pillow if needed)
./batch_convert.sh
```
