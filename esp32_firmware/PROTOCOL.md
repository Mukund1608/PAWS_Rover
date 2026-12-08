# Classic ESP32 rover link

UART0 uses 115200 baud, 8N1. Messages are newline-delimited ASCII.

| Packet | Meaning |
|---|---|
| CMD,throttle,steering | Drive command. Steering is limited to ±30°. Forward motion requires fresh sonar and at least 40 cm of clearance. |
| CNO,throttle,steering | The Pi authorizes forward motion without a distance when the camera confirms clearance. Forward throttle is capped at 12%. A close echo or sonar data older than 300 ms stops forward motion. |
| MTEST,throttle,steering | Manual test command with sonar bypass and throttle limited to ±20%. |
| PUMP,0 or PUMP,1 | Pump request from the Pi or reported output state from the ESP32. |
| MOTOR,throttle,steering | Latest applied motor and steering command. |
| SONAR,cm | Measured front distance in centimetres. |
| SONAR,NO_ECHO or SONAR,NO_RANGE | Fresh sonar update without a usable distance. The Pi displays either as No echo. |
| ACC,270,x,y,z | BMI270 acceleration in m/s². ACC,INVALID means the sample is unavailable. |
| IMU,ax,ay,az,gx,gy,gz | BMI270 acceleration in m/s² and gyro rate in degrees per second. IMU,INVALID means the sample is unavailable. |
| ATT,yaw,ready | Integrated yaw in degrees. A ready value of 1 indicates usable heading. |
| YAW_DIAG,2 and YAW_TIMING | Gyro timing diagnostic version and sample-gap diagnostics. |

The STM32 power board has a separate UART and GPIO shutdown handshake. See [wiring](../docs/WIRING_COMPLETE.md).
