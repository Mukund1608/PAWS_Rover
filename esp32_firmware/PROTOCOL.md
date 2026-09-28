# Pi <-> ESP32 serial protocol

One USB serial connection, 115200 baud (our choice -- nothing measured
this, both sides just need to agree, so this is it). Plain text, one
message per line, newline-terminated (`\n`). This is deliberately the
simplest possible protocol to get driving working tonight -- not
designed for anything beyond what's needed right now.

Device path on the Pi is not yet confirmed -- run `ls /dev/tty*` on the
Pi before and after plugging in the ESP32 to see which one appears
(commonly `/dev/ttyUSB0` for a CP2102/CH340 USB-serial chip, which is
what the DevKitV1 uses).

## ESP32 -> Pi

```
GPS,<lat>,<lon>
```
Sent whenever the ESP32 has a valid GPS fix, up to 5 times/second.
`lat`/`lon` are decimal degrees, 6 decimal places.

```
IMU,<accel_x>,<accel_y>,<accel_z>,<gyro_x>,<gyro_y>,<gyro_z>
```
Sent up to 10 times/second if the BMI270 is connected and detected at
boot. Not required for driving tonight (see below) -- sent best-effort
for future use. Units: m/s^2 for accel, rad/s for gyro (whatever the
Adafruit BMI270 library's `sensors_event_t` gives natively -- not
converted).

```
WARN,<message>
```
Informational only (e.g. "IMU not found"). The Pi side should ignore
lines it doesn't recognize rather than erroring on them, since this
keeps the protocol easy to extend later.

## Pi -> ESP32

```
CMD,<throttle>,<steering_deg>
```
Sent continuously by `heading_bridge.py` (targeting ~2 Hz, matching its
`LOOP_HZ`). `throttle` in [-1.0, 1.0]. `steering_deg` in
[-30.0, 30.0] (must match `compute_ackermann_command`'s
`max_steering_deg`, currently 30.0 by default on both sides).

**Failsafe**: the firmware stops the motors (throttle=0, steering=0) if
it hasn't received a `CMD` line in the last 1000ms. This means the Pi
process needs to keep sending commands continuously even to "hold
still" -- there's no separate stop message, just stop sending
non-zero throttle (or exit/disconnect, which triggers the failsafe).

## Why GPS course-over-ground instead of the IMU for heading

The BMI270 is accelerometer + gyroscope only -- no magnetometer, so it
cannot give an absolute compass heading on its own (gyro-only heading
drifts over time with no way to correct it against true north). Until
a magnetometer is added, `read_compass_heading_deg()` on the Pi side
computes heading from two consecutive GPS fixes instead (the direction
of travel) -- this only works once the rover has moved a little and is
actually moving, which is an accepted limitation for tonight's test,
not a bug.

## Known unverified assumptions (check these on the bench first)

- **ESC neutral point**: this firmware assumes `throttle=0` should map
  to the ESC's PWM center (1500us). Some ESCs (especially forward-only
  ones) treat 1000us as "stopped" and only go up from there. **Test
  this with the wheels off the ground before trusting it on the
  rover** -- if throttle=0 makes the motor spin, swap the mapping in
  `writeMotorOutputs()` in the `.ino` file.
- **Steering sign**: positive `steering_deg` should steer the direction
  `compute_ackermann_command`'s docstring describes (target
  clockwise-of-current = steer right). Verify on the bench; if it's
  backwards, flip the sign in `writeMotorOutputs()`, not in the Python
  controller.
- **GPS baud rate**: set to 9600 (NEO-6M's default) in the firmware.
  Nobody confirmed this against the actual module -- if GPS data never
  arrives, this is the first thing to check.
