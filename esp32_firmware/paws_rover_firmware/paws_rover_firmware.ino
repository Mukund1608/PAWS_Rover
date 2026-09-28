/*
 * PAWS Rover -- ESP32 hub firmware.
 *
 * The ESP32 is the hub for every sensor/actuator on the rover: GPS and
 * the IMU are both wired to it (not the Pi), and it drives the ESC
 * (throttle) and steering servo directly. It talks to the Raspberry Pi
 * over the single USB serial connection, using a simple text protocol
 * -- see PROTOCOL.md in this same folder for the exact line formats.
 * The Pi-side code that speaks this protocol is nav/scripts/esp32_link.py.
 *
 * Wiring (from the hardware team, 2026-09-28):
 *   GPS module   -> ESP32 GPIO16 (RX2, GPS TX -> here), GPIO17 (TX2, optional)
 *   BMI270 IMU   -> ESP32 GPIO21 (SDA), GPIO22 (SCL), I2C
 *   ESC (QuicRun 1060) -> ESP32 GPIO18, standard RC PWM (1000-2000us)
 *   Steering servo      -> ESP32 GPIO19, standard RC PWM (1000-2000us)
 *   Pi <-> ESP32 -> USB (native USB-serial on the DevKitV1's CP2102/CH340)
 *
 * GPS baud rate: 9600 (NEO-6M default -- not confirmed by the hardware
 * team, verify against the real module and change GPS_BAUD below if wrong).
 * Pi <-> ESP32 baud rate: 115200 -- this is OUR choice (nothing measured
 * it, we're defining this side of the link), must match esp32_link.py.
 *
 * Required Arduino libraries (Library Manager):
 *   - TinyGPSPlus       (parses NMEA from the GPS module)
 *   - ESP32Servo        (PWM output for the ESC + steering servo)
 *   - Adafruit BMI270    (IMU -- optional; firmware runs fine without it
 *                          wired up, IMU lines just won't be sent)
 *   - Adafruit Unified Sensor (BMI270 dependency)
 */

#include <TinyGPSPlus.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_BMI270.h>

// ---- Pins ----
#define GPS_RX_PIN 16   // ESP32 RX2 <- GPS TX
#define GPS_TX_PIN 17   // ESP32 TX2 -> GPS RX (optional, GPS is usually read-only)
#define ESC_PIN 18
#define STEERING_SERVO_PIN 19
#define IMU_SDA_PIN 21
#define IMU_SCL_PIN 22

// ---- Baud rates ----
#define GPS_BAUD 9600        // NEO-6M default -- verify against the real module
#define PI_LINK_BAUD 115200  // our choice for the USB link to the Pi

// ---- RC PWM pulse widths (microseconds), standard for both ESCs and servos ----
#define PWM_MIN_US 1000
#define PWM_CENTER_US 1500
#define PWM_MAX_US 2000

// ---- How often to relay sensor data to the Pi ----
#define GPS_SEND_INTERVAL_MS 200   // 5 Hz
#define IMU_SEND_INTERVAL_MS 100   // 10 Hz

HardwareSerial GPSSerial(2);  // UART2 -- GPIO16/17
TinyGPSPlus gps;

Servo esc;
Servo steeringServo;

Adafruit_BMI270 bmi;
bool imuAvailable = false;

unsigned long lastGpsSendMs = 0;
unsigned long lastImuSendMs = 0;

// Most recent command received from the Pi. Defaults to "stopped,
// centered" so the rover doesn't do anything unexpected if the Pi link
// drops -- see the failsafe timeout in loop().
float currentThrottle = 0.0;   // [-1.0, 1.0]
float currentSteeringDeg = 0.0; // [-30.0, 30.0], matches
                                 // paws_nav.heading_controller.compute_ackermann_command's
                                 // default max_steering_deg
unsigned long lastCommandMs = 0;
#define COMMAND_FAILSAFE_MS 1000  // stop the rover if no command for this long

void setup() {
  Serial.begin(PI_LINK_BAUD);
  GPSSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  esc.attach(ESC_PIN, PWM_MIN_US, PWM_MAX_US);
  steeringServo.attach(STEERING_SERVO_PIN, PWM_MIN_US, PWM_MAX_US);
  writeMotorOutputs(0.0, 0.0);  // start stopped/centered

  Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
  imuAvailable = bmi.begin_I2C();
  if (!imuAvailable) {
    Serial.println("WARN,IMU not found -- continuing without it");
  }

  lastCommandMs = millis();
}

void loop() {
  // 1. Feed any available GPS bytes to the parser.
  while (GPSSerial.available() > 0) {
    gps.encode(GPSSerial.read());
  }

  // 2. Relay a GPS line to the Pi at GPS_SEND_INTERVAL_MS, if we have a fix.
  unsigned long now = millis();
  if (now - lastGpsSendMs >= GPS_SEND_INTERVAL_MS) {
    lastGpsSendMs = now;
    if (gps.location.isValid()) {
      Serial.print("GPS,");
      Serial.print(gps.location.lat(), 6);
      Serial.print(",");
      Serial.println(gps.location.lng(), 6);
    }
  }

  // 3. Relay an IMU line at IMU_SEND_INTERVAL_MS, if the sensor is present.
  //    Not required for driving tonight (heading comes from GPS
  //    course-over-ground instead, since the BMI270 has no
  //    magnetometer) -- sent best-effort for future use/diagnostics.
  if (imuAvailable && now - lastImuSendMs >= IMU_SEND_INTERVAL_MS) {
    lastImuSendMs = now;
    sensors_event_t accel, gyro, temp;
    bmi.getEvent(&accel, &gyro, &temp);
    Serial.print("IMU,");
    Serial.print(accel.acceleration.x, 3); Serial.print(",");
    Serial.print(accel.acceleration.y, 3); Serial.print(",");
    Serial.print(accel.acceleration.z, 3); Serial.print(",");
    Serial.print(gyro.gyro.x, 3); Serial.print(",");
    Serial.print(gyro.gyro.y, 3); Serial.print(",");
    Serial.println(gyro.gyro.z, 3);
  }

  // 4. Read any command line(s) from the Pi.
  while (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    handleCommandLine(line);
  }

  // 5. Failsafe: if we haven't heard from the Pi recently, stop.
  if (now - lastCommandMs > COMMAND_FAILSAFE_MS) {
    writeMotorOutputs(0.0, 0.0);
  }
}

void handleCommandLine(String line) {
  line.trim();
  // Expected format: "CMD,<throttle>,<steering_deg>"
  if (!line.startsWith("CMD,")) {
    return;
  }
  int firstComma = line.indexOf(',');
  int secondComma = line.indexOf(',', firstComma + 1);
  if (secondComma < 0) {
    return;
  }
  float throttle = line.substring(firstComma + 1, secondComma).toFloat();
  float steeringDeg = line.substring(secondComma + 1).toFloat();

  currentThrottle = constrain(throttle, -1.0, 1.0);
  currentSteeringDeg = constrain(steeringDeg, -30.0, 30.0);
  lastCommandMs = millis();

  writeMotorOutputs(currentThrottle, currentSteeringDeg);
}

void writeMotorOutputs(float throttle, float steeringDeg) {
  // Map throttle [-1, 1] -> ESC pulse width [PWM_MIN_US, PWM_MAX_US],
  // centered at PWM_CENTER_US (stopped). NOTE: many ESCs (including
  // budget brushed ESCs like the QuicRun 1060 in RC-car mode) treat
  // this range as forward/reverse around a center "neutral" -- but
  // some are forward-only and expect PWM_MIN_US as the stopped/idle
  // point instead. VERIFY THIS on the bench (throttle=0 should mean
  // "motor doesn't spin") before trusting this mapping on the rover.
  int escPulseUs = PWM_CENTER_US + (int)(throttle * (PWM_MAX_US - PWM_CENTER_US));
  esc.writeMicroseconds(escPulseUs);

  // Map steering_deg [-30, 30] -> servo pulse width, centered at
  // PWM_CENTER_US (straight ahead). VERIFY the sign: positive
  // steering_deg should turn the same direction compute_ackermann_command's
  // docstring says (target-clockwise-of-current = steer right) -- if
  // it's backwards on the bench, flip the sign here, not in the Python code.
  int servoPulseUs = PWM_CENTER_US + (int)((steeringDeg / 30.0) * (PWM_MAX_US - PWM_CENTER_US));
  steeringServo.writeMicroseconds(servoPulseUs);
}
