# Classic ESP32 30-pin rover wiring

Target identified on USB COM8: ESP32-D0WD-V3 rev3.1, 4MB flash,
MAC 3c:8a:1f:5e:7e:54. All ESP pin numbers below are GPIO labels, not physical positions.

| ESP32 GPIO | Connection |
|---|---|
| 25 | ESC signal |
| 26 | Steering servo signal |
| 27 | Ultrasonic TRIG |
| 34 | Ultrasonic ECHO through divider |
| 21 | KX134 SDA |
| 22 | KX134 SCL |
| 3 RX0 | Pi physical pin8 / GPIO14 TX |
| 1 TX0 | Pi physical pin10 / GPIO15 RX |
| GND | Pi physical pin6 and component common ground |
| EN | Pi physical11 / GPIO17, through1k ohm |
| 0 / BOOT | Pi physical13 / GPIO27, through1k ohm |
| 32 RX | Optional GPS TX |
| 33 TX | Optional GPS RX |
| 3V3 | KX134 VCC |

Echo divider: sensor ECHO -> 2.2k ohm -> GPIO34 junction -> 3.3k ohm -> GND.
Sensor ultrasonic VCC goes to regulated5V; GND to common ground.
GPIO34 is input-only with no internal pull-down; keep the divider's ground resistor.
Pi UART0 uses ESP GPIO3/1 for both ROM flashing and rover commands.
GPIO19/23 are no longer used. Disconnect ESP USB during Pi GPIO control/programming.
Power the ESP from regulated5V at its5V/VIN pin with common ground.
Pi control lines only pull low or release to high impedance; board pull-ups hold EN/BOOT high.
Do not reuse the S3 wiring on this board, especially GPIO6/7 (internal flash).
USB was used for initial setup; disconnect it for GPIO UART0 programming. Keep ESC/servo on suitable separate power,
with common ground. Never connect the ESC6V BEC output to Pi/ESP power.
Camera and SPH0645 microphone wiring on the Pi is unchanged.

Build: Arduino-ESP32 3.3.12, esp32:esp32:esp32,
FlashMode=dio, FlashFreq=40, FlashSize=4M, PSRAM=disabled.
Firmware selects this map with CONFIG_IDF_TARGET_ESP32; S3 map remains separate.
20% cap, optional IMU, sonar bypass and UART-primary/Wi-Fi-backup configuration retained.
Status: automatic GPIO programming verified on the physical rover, all hashes verified.
Pi reset into application automatically; live UART0 motor/sonar telemetry verified.
Dashboard Off, motor neutral. 118 local tests pass. No movement commanded.

## Automatic upload on Pi (motor power disconnected)

sudo /home/sdp/paws-venv/bin/python /home/sdp/paws-rover/nav/scripts/flash_esp_gpio.py --image-dir /home/sdp/paws-rover/esp32_firmware/build-classic

Probe boot control and flash ID only: use --probe instead of --image-dir.
The script stops the dashboard, pulls BOOT low, pulses EN low, releases EN,
then releases BOOT. esptool uses --before no_reset --after no_reset.
On successful upload it releases BOOT and pulses EN to boot the application;
the dashboard restarts Off. On failure it releases both lines and leaves the
service stopped. GPIO0 low at reset selects the ROM downloader; GPIO0 high
at reset selects normal flash boot. No permanently wired BOOT-to-GND jumper.
Reference: https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html

Current sensor is accelerometer-only KX134; see KX134_SETUP.md.
