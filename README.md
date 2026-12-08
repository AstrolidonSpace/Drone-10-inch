# Drone Step-by-Step (ESP32 + PlatformIO)

- **Core 0 (`wifiControlTask`)**: Runs `processUdpData()`, disconnection failsafe (`800 ms`), and status LED (`GPIO 2`) unrestricted by flight logic.
  - **SSID**: `ESP-DRONE_F09E9E21DB55` | **Password**: `12345678` | **AP IP**: `192.168.43.42` | **UDP Port**: `2390`
- **Core 1 (`loop()`)**:
  - Reads `Input_Roll`, `Input_Pitch`, `Input_Yaw`, `thrust`, and `linkConnected` thread-safely via `getControlInputs(...)`.
  - Runs MPU6050 IMU (`SDA = GPIO 21`, `SCL = GPIO 22`) and 1D Kalman filter (`DT = 0.004`, `250 Hz`) in a non-blocking `micros()` loop (`LOOP_INTERVAL_US = 4000`).
  - Prints IMU angles/rates and Wi-Fi inputs to Serial Monitor (`115200` baud) every `100 ms`.
