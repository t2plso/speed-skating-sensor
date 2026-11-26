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

The monitor output is CSV with columns:

```csv
time_ms,status,angle_deg,axis_x,axis_y,axis_z,baseline_samples
```

Keep the sensor still while the initial 40 samples are collected. Send `r` in the Serial Monitor to capture a new baseline. The reported rotation axis is expressed in the baseline sensor coordinate frame.
