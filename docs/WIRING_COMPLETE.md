# PAWS Rover: complete wiring

Use this map for the **Raspberry Pi 5 and classic 30-pin ESP32**. It supersedes
the old ESP32-S3 pin map. Raspberry Pi pin numbers below are **physical header
positions**. ESP32 numbers are **GPIO labels**.

Power everything off before rewiring. Leave the drive battery and pump power
disconnected during initial checks. The cause of previously reported unexpected
motor movement during pump operation has not been resolved.

## Power and grounds

| From | To |
| --- | --- |
| STM32 PCB buck output | Pi 5 V header inputs and common ground |
| Regulated 5 V and supply negative | ESP32 VIN/5V and GND. Use one source at a time: this feed or ESP32 USB power. |
| Pi physical pin 6 (GND) | ESP32 GND |
| Rated drive battery + / − | ESC battery input + / −, matching polarity |
| ESC's two brushed motor outputs | Drive motor's two terminals |
| Rated servo supply + / − | Servo power and ground |
| Servo supply negative, ESC receiver ground, sensor grounds | ESP32/common GND |

Run load current back to the appropriate supply instead of through Pi or ESP32
header jumpers. Insulate the ESC's red BEC lead unless it intentionally powers
a compatible servo. Never feed the 6 V BEC output into the Pi or ESP32, and
never tie two supplies together on the servo power line.

## Pi to ESP32 UART, reset, and BOOT

| Pi physical pin | ESP32 pin | Purpose |
| --- | --- | --- |
| **8** (GPIO14/TX) | **RX0 / GPIO3** | Commands from Pi |
| **10** (GPIO15/RX) | **TX0 / GPIO1** | Telemetry from ESP32 |
| **6** (GND) | **GND** | Shared reference |
| **11** (GPIO17) | **EN** through **1 kΩ** | Optional remote reset |
| **13** (GPIO27) | **GPIO0 / BOOT** through **1 kΩ** | Optional automatic flashing |

UART uses 3.3 V logic at 115200 baud (8N1). TX crosses to RX. EN and BOOT
connections are optional for communication. If GPIO0 isn't exposed, leave that
wire disconnected while troubleshooting. An existing soldered BOOT lead goes to
the GPIO0 side of the button. Don't leave GPIO0 shorted to ground: that selects
download mode at reset. Disconnect ESP32 USB before Pi GPIO flashing.
[Espressif boot mode guide](https://docs.espressif.com/projects/esptool/en/latest/esp32/advanced-topics/boot-mode-selection.html)

## ESP32 peripherals

| Peripheral wire | Connect to |
| --- | --- |
| ESC receiver signal | **GPIO25** |
| ESC receiver ground | ESP32 GND |
| Steering servo signal | **GPIO23 (D23)**. The classic sketch reverses the PWM polarity from the first GPIO23 test build, which steered opposite the controls. Verify left/right after flashing. |
| Steering servo power and ground | Rated servo supply; common signal ground |
| Ultrasonic VCC / GND | Regulated **5 V / common GND** |
| Ultrasonic TRIG | **GPIO14** |
| Ultrasonic ECHO | Through the divider below to **GPIO34** |
| BMI270 Qwiic 3V3 / GND | ESP32 **3V3 / GND** |
| BMI270 Qwiic SDA | **GPIO21** |
| BMI270 Qwiic SCL | **GPIO22** |


ECHO divider: sensor ECHO → **2.2 kΩ** → junction at **GPIO34**. Connect
**3.3 kΩ** from that same junction to **GND**. Don't feed a 5 V ECHO directly
into GPIO34.

## 5 V pump relay

| Terminal or wire | Connect to |
| --- | --- |
| Relay IN | ESP32 **GPIO15** |
| Relay VCC | Regulated **5 V** |
| Relay GND | ESP32/common GND |
| Relay COM | Pump supply **+5 V** |
| Relay NO | Pump red (+) |
| Pump black (−) | Pump supply negative |
| Relay NC | Leave disconnected |

Firmware uses **HIGH = ON**. Verify that the module accepts 3.3 V active-high
control without feeding 5 V back into GPIO15. GPIO15 has an internal pull-up at
reset. With pump power disconnected, verify the relay stays off through
power-up and reset before reconnecting the pump. Keep drive power disconnected
during pump troubleshooting.

## Pi camera, microphone, and network

| Peripheral | Pi connection |
| --- | --- |
| SPH0645 VCC | Physical **pin 1** (3.3 V) |
| SPH0645 GND and SEL | GND, e.g. physical **pin 6** |
| SPH0645 BCLK | Physical **pin 12** (GPIO18) |
| SPH0645 WS / LRCL | Physical **pin 35** (GPIO19) |
| SPH0645 DOUT | Physical **pin 38** (GPIO20) |
| Camera Module 3 | Pi **CAM/DISP** connector with a Pi 5 camera ribbon; latch both ends with power off |
| Optional AI HAT+ | Pi **PCIe ribbon and GPIO header**, using its supplied connectors |
| Laptop Ethernet | Pi **RJ45 Ethernet** port |

## First check after rewiring

1. Connect only Pi and ESP32 power and the three UART wires: Pi physical pins
   **8, 10, and 6**.
2. Press ESP32 RST once without holding BOOT. Open the dashboard on port
   **8082** and check that the ESP32 reports connected.
3. Power off before reconnecting each peripheral. Verify sonar and accelerometer
   readings before troubleshooting drive or pump power.

## STM32 power board

Pi physical pin 7 (GPIO4 TX) goes to PCB PB7 RX. Pin 29 (GPIO5 RX) receives PB6 TX. UART2 at 115200 baud has been verified in both directions. Request uses pin 31 (GPIO6); confirm uses pin 32 (GPIO12). Shutdown signaling and buck cutoff have not been validated. The dashboard gives a charging reminder at 3.50 V per cell group.

The BMI270 provides acceleration, gyro measurements, and relative heading. GPS was removed. Search corrects heading using the BMI270 and estimates distance using the 0.54 m/s calibration at 12% throttle. The dashboard exposes pump-on in Off mode; verify the installed driver and previously reported motor interaction before powered pump testing.
