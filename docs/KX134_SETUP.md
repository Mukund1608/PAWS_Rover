# SparkFun KX13x accelerometer

Photos identify a KX134 board. This is a 3-axis accelerometer, not a gyro/heading
sensor. Firmware supports WHO_AM_I 0x46 (KX134) and 0x3D (KX132), probes I2C
0x1E and0x1F, and tries SDA21/SCL22 first with swapped fallback. No gyro/yaw
values are synthesized. ATT readiness remains false; movement stays independent
of this sensor with the existing open-loop profile and20% cap.

| Board label | Classic ESP32 |
|---|---|
| 3V3 | 3V3 |
| GND | GND |
| SDA / SDI | GPIO21 |
| SCL / SCLK | GPIO22 |
| CS, ADR/SDO, TRIG, INT1, INT2 | Leave unused with factory I2C jumpers |

TRIG on the KX13x is its FIFO control input, not the ultrasonic trigger.
Factory ADR and I2C jumper settings must be retained for normal I2C operation.
Do not apply5V. KX134 configured high-resolution,+/-8g,50Hz; KX132+/-2g.
Driver uses CNTL1 standby before ODCNTL changes, then enables high-resolution
operation. XYZ signed16-bit little-endian values convert to m/s2; the dashboard
displays g. Gravity is retained (a stationary sensor should have magnitude near1g).
ACC,model,ax,ay,az telemetry is separate from IMU/ATT. Missing/invalid/stale
samples are shown unavailable; the parser never treats acceleration as gyro.
Firmware retries detection if the sensor disconnects. Flash via existing automatic
GPIO uploader; keep motor power off. No button presses needed once wired.

Sources:
- https://learn.sparkfun.com/tutorials/triple-axis-accelerometer-breakout---kx13x-qwiic-hookup-guide-/hardware-overview
- https://cdn.sparkfun.com/assets/4/7/f/9/9/KX134-1211-Technical-Reference-Manual-Rev-1.0.pdf
- https://github.com/sparkfun/SparkFun_KX13X_Arduino_Library

Status (2026-10-20): Recovery flash completed; bootloader, partition table and
application hashes verified. Automatic reset and UART telemetry verified; dashboard
restarted Off. Sensor identifies as KX132 on SDA21/SCL22, despite the earlier
KX134 identification from photos. Live acceleration observed around
[5.308, -7.178, -4.153] m/s2 (about 1g magnitude). Some samples were INVALID,
so readings are intermittent. Pi still reports active undervoltage 0x50005.
126 tests passed locally and on Pi before deployment.

Firmware recovery improvement (October 21): retry isolated I2C failures at20ms
poll interval; mark disconnected only after5 consecutive failures, retry probe
after1s; explicit100kHz bus and20ms timeout. Existing200ms sample freshness
guard retained. KX132 cannot provide yaw; heading remains steering/time estimated.

October21 recovery: modified firmware fully flashed and hash verified through
Pi-managed job after first attempt interrupted by Pi reboot. Live 100-sample
check:87 available, longest unavailable run0.2s; occasional I2C/read gaps remain.
No multi-second gap observed in this20s window. Camera/UART healthy, Off,0x0.
