# Drone Step-by-Step (ESP32 + PlatformIO)

Step 1: Dual-core Wi-Fi CRTP-over-UDP control link from `Drone`, tested via Serial Monitor (`115200` baud).

- **Core 0 (`wifiControlTask`)**: Runs `processUdpData()`, disconnection failsafe (`800 ms`), and status LED (`GPIO 2`) without blocking on flight logic.
- **Core 1 (`loop()`)**: Reads `Input_Roll`, `Input_Pitch`, `Input_Yaw`, `thrust`, and `linkConnected` thread-safely via `getControlInputs(...)` (ready for IMU, sensor fusion, and PID).
- **SSID**: `ESP-DRONE_F09E9E21DB55`
- **Password**: `12345678`
- **AP IP**: `192.168.43.42`
- **UDP Port**: `2390`
