# Upright and upside-down IMU support

Firmware accepts a level BMI270 with either +Z up or +Z down. Keep rover
stationary in Off for about4�6s after reset. It measures gyro bias and
latches the gravity sign, then corrects clockwise yaw for that orientation.
Movement, tilt or sample gaps reset calibration sampling; stale data still
blocks Auto. Startup reports BMI270 calibrated Z-up/Z-down. Remounting
requires a reset and recalibration. Confirm clockwise yaw by manually
rotating the rover before any driving. Raw IMU telemetry remains in the
sensor's own axes; ATT yaw is corrected for mounting.

This supersedes older instructions below requiring only +Z up.

# Current Pi link: GPIO UART

The Pi link now uses 115200 baud, 8N1 on ESP32 UART0: RX44/TX43.
Pi5 physical pin8 (GPIO14 TX) -> ESP GPIO44 RX; ESP GPIO43 TX ->
Pi physical pin10 (GPIO15 RX); Pi pin6 GND -> ESP GND.
Use 3.3V logic. See [UART_SETUP.md](../UART_SETUP.md).
Previous USB communication instructions below are historical.
USB remains available for flashing/power; rover commands and telemetry use UART.

# PAWS CSV v2 — Pi / ESP32

USB serial: 115200 baud, newline-terminated ASCII. One process owns the port.
Use this firmware with this folder's nav/scripts/esp32_link.py. The older
Shashwat JSON server/firmware is a different protocol; stop its service before
flashing or using this template. Do not run both serial owners.

ESP32 sends:

```
READY,PAWS_CSV_2
GPS,42.123456,-72.123456
GPS,INVALID
IMU,ax,ay,az,gx,gy,gz
IMU,INVALID
ATT,relative_clockwise_yaw_deg,calibrated_0_or_1
SONAR,distance_cm
SONAR,INVALID
MOTOR,actual_throttle,actual_steering_deg
WARN,message
```

SONAR arrives every ~100ms (bounded 25ms echo wait); GPS, IMU, ATT and MOTOR
every ~200ms. GPS requires a valid fix younger than 1500ms, but GPS is never
required for manual or radius Auto mode. Missing GPS is explicitly invalid.
IMU acceleration is m/s²; gyro rad/s. ATT is bias-corrected relative yaw, not
magnetic/true north. Mount BMI270 flat with +Z up; calibrate stationary in Off
for about 4–6 seconds. Firmware probes 0x68/0x69 and checks chip ID 0x24.
Pi discards stale GPS at 1.5s, IMU/ATT at 0.5s, SONAR at 0.35s.

Pi sends:

```
CMD,throttle,steering_deg
```

Throttle is clamped to ±0.20; steering to ±30 degrees. Positive steering is
right; firmware reverses the installed servo linkage once. ESC neutral is
1500us, capped to 1400–1600us. Servo range is 1250–1750us. PWM is 50Hz.
Commands must keep arriving: 500ms timeout stops/centres; 2s watchdog resets
the ESP32. Malformed/nonfinite/oversized commands stop. Startup is neutral.

Forward motion requires a fresh valid local ultrasonic echo at least 40cm
away; the ESP32 enforces this independently of Pi software. The Pi also
checks stale sonar. Reverse has no rear obstacle protection.

The Auto dashboard requires fresh camera, calibrated ATT and sonar. Its
browser lease expires in 1s, stopping commands. No automatic restart/resume.
