# MobileGPS
A handheld GPS embedded system allowing the user to see positioning on the latitude and longitude scale as well as functioning as a compass using and IMU sensor
## Dependencies

### Software Requirements

- Arduino IDE 2.x
- ESP32 Arduino Board Package

<title>Required Libraries </title>

| Library | Purpose | Installation |
|---|---|---|
| Wire | I2C communication | Built-in |
| SparkFun BNO08x Arduino Library | IMU communication and orientation | Library Manager |
| TinyGPSPlus | GPS data parsing | Library Manager |

### Installation

1. Clone this repository.
2. Open Arduino IDE.
3. Navigate to Tools → Manage Libraries.
4. Install the required libraries listed above.
5. Select the appropriate development board.
6. Open the corresponding `.ino` file.
7. Compile and upload the firmware.