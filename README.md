# Speed Skating Sensor

Firmware for an ESP32-C3 and Adafruit BNO08x IMU. The firmware captures an averaged baseline orientation, then reports the relative rotation as angle and axis using quaternions.

## Firmware modules

- `SensorManager` owns the BNO08x connection, report polling, and sensor retries.
- `MeasurementManager` owns baseline capture and the existing quaternion measurements.
- `CsvStorage` owns LittleFS, CSV rows, clear confirmation, and the locked download stream.
- `WebServerManager` owns the Wi-Fi access point, HTTP routes, and Wi-Fi diagnostics.
- `main.cpp` initializes the modules, routes Serial commands, and coordinates the main loop.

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

The firmware prints records to the Serial Monitor. Calibration and system status rows are kept in the legacy `/measurements.csv` file. Each web or Serial `s`→`p` recording session gets its own `/measurement_XXXXXX.csv` file in LittleFS. Measurement rows use this schema:

```csv
time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples,q_w,q_x,q_y,q_z,delta_angle_deg,delta_axis_x,delta_axis_y,delta_axis_z
```

Keep the left sensor still while the initial 40 samples are collected. After calibration, measurements start paused. In the Serial Monitor, send `s` to start and `p` to pause measurement rows. Send `r` to capture a new baseline; after recalibration, send `s` to resume.

## Left sensor coordinate system

All quaternion vector components and rotation axes in CSV measurement rows are expressed in the left-skate coordinate system. The mapping from BNO08x sensor coordinates is `(skate X, skate Y, skate Z) = (sensor Y, sensor Z, sensor X)`, with positive signs preserved. The quaternion scalar `q_w` and angle magnitudes are unchanged; `q_x`, `q_y`, `q_z`, `axis_*`, and `delta_axis_*` use the mapped axes. Angles are nonnegative magnitudes, and the signed axis components indicate direction.

| Left-skate direction | Mapped component | Opposite direction |
| --- | --- | --- |
| Outside edge | `X+` | Inside edge `X−` |
| Heel lift | `Y+` | Toe lift / heel lowering `Y−` |
| Toe inward | `Z+` | Toe outward `Z−` |

The same coordinate conversion is applied to the baseline-relative rotation quaternion, the absolute orientation quaternion written to `q_*`, and the incremental rotation axis. The raw sensor quaternion remains in sensor coordinates internally for baseline and delta calculations.

## Download the CSV over Wi-Fi

The ESP32 starts a password-protected Wi-Fi access point:

- Network: `SkatingSensor`
- Password: `SkateSensor123`
- Band: 2.4 GHz; configured channel: 6
- Download page: `http://192.168.4.1/`
- Direct CSV download: `http://192.168.4.1/download`

The Serial Monitor prints the actual access point SSID, Wi-Fi mode, IP address, channel, client count, and separate AP, HTTP server, and task states. It also reports client count changes, probe requests, station association/disconnection events, disconnection reasons, and DHCP assignment. Connect a phone or computer to that Wi-Fi network, then open the download page at the reported IP. The file is appended across reboots and is not cleared after downloading. LittleFS has finite capacity, so download the file before the flash partition fills. If LittleFS cannot mount, the firmware reports an error and leaves the filesystem untouched; it never formats automatically.

The web page shows the sensor mode, the last command, whether calibration or recording is still in progress, and the active session filename. It provides start, pause, latest CSV download, and a separate recalibration (`R`) command. Web control requests enter a FreeRTOS queue and are applied by the main loop. The file list lets you download each recording session or delete a completed session; the active recording and legacy status file cannot be deleted. The Serial `c` confirmation still clears only `/measurements.csv`.
