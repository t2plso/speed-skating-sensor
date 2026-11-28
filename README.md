# Speed Skating Sensor

Firmware for an ESP32-C3 and Adafruit BNO08x IMU. The firmware captures an averaged baseline orientation, then reports the relative rotation as angle and axis using quaternions.

## Hardware and settings

- Board: ESP32-C3 DevKitM-1
- IMU: Adafruit BNO08x over I2C
- SDA: GPIO 8
- SCL: GPIO 9
- I2C address: `0x4B`
- Report: `SH2_ROTATION_VECTOR`, every 50,000 microseconds
- Serial Monitor: 115200 baud

## Build and upload

Open this folder in PlatformIO, build the `esp32-c3-devkitm-1` environment, then upload the firmware. Open the Serial Monitor at 115200 baud.

The firmware appends CSV records to `/measurements.csv` in LittleFS and also prints each record to the Serial Monitor. The file has these columns:

```csv
time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples
```

Keep the sensor still while the initial 40 samples are collected. After calibration, measurements start paused. In the Serial Monitor, send `s` to start and `p` to pause measurement rows. Send `r` to capture a new baseline; after recalibration, send `s` to resume. The reported rotation axis is expressed in the baseline sensor coordinate frame.

## Download the CSV over Wi-Fi

The ESP32 starts a password-protected Wi-Fi access point:

- Network: `SkatingSensor`
- Password: `SkateSensor123`
- Band: 2.4 GHz; configured channel: 6
- Download page: `http://192.168.4.1/`
- Direct CSV download: `http://192.168.4.1/download`

The Serial Monitor prints the actual access point SSID, Wi-Fi mode, IP address, channel, client count, and separate AP, HTTP server, and task states. It also reports client count changes, probe requests, station association/disconnection events, disconnection reasons, and DHCP assignment. Connect a phone or computer to that Wi-Fi network, then open the download page at the reported IP. The file is appended across reboots and is not cleared after downloading. LittleFS has finite capacity, so download the file before the flash partition fills. If LittleFS cannot mount, the firmware reports an error and leaves the filesystem untouched; it never formats automatically.
