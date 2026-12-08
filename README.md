# PAWS Rover

The dashboard serves manual drive, autonomous search, battery and audio status, camera detection and supervised rover tests. The Pi runs the dashboard and audio services. The ESP32 controls the motor, steering, sonar and pump. The STM32 reports power telemetry.

- [Pi setup and models](docs/PI_SETUP.md)
- [Hardware and wiring](docs/WIRING_COMPLETE.md)
- [Dashboard tests](docs/ROVER_TESTS.md)
- [ESP32 serial protocol](esp32_firmware/PROTOCOL.md)

For laptop simulation install nav/requirements.txt and run python nav/scripts/rover_dashboard.py. Open localhost:8082. Run python -m pytest nav/tests for regression tests.

Open [paws_rover_firmware.ino](esp32_firmware/paws_rover_firmware/paws_rover_firmware.ino) in Arduino IDE with Arduino-ESP32 3.x and select **ESP32 Dev Module** for the NodeMCU ESP-32S. The BMI270 library and calibration are included. The Pi communicates with the ESP32 over UART0. ESP32 Wi-Fi is disabled. Disconnect rover power and peripherals before USB flashing. Verify steering direction and sonar readings after reconnecting.

The Pi deployment uses the normal lawnmower route with BMI270 heading correction, obstacle avoidance, and a 0.54 m/s distance estimate at 12% throttle.
