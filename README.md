# Drone Step-by-Step (ESP32 + PlatformIO)

- **Core 0 (`wifiControlTask`)**: Runs `processUdpData()`, disconnection failsafe (`800 ms`), status LED (`GPIO 2`), and a minimal non-blocking `WebServer` (`http://192.168.43.42/`) for live Angle PID tuning, Start/Stop logging, and CSV download without blocking Core 1.
  - **SSID**: `ESP-DRONE_F09E9E21DB55` | **Password**: `12345678` | **AP IP**: `192.168.43.42` | **UDP Port**: `2390`
- **Core 1 (`loop()`)**:
  - Reads `Input_Roll`, `Input_Pitch`, `Input_Yaw`, `thrust`, and `linkConnected` thread-safely via `getControlInputs(...)`.
  - Runs MPU6050 IMU (`SDA = GPIO 21`, `SCL = GPIO 22`), 1D Kalman angle filter, BME280 barometer + 2D altitude Kalman filter (`AltitudeKalman`, `VerticalVelocityKalman`), and cascaded Angle/Rate PID (`ANGLE_MODE = true`, ArduPilot 10-inch F450 baseline converted to `deg/s` -> `us` with `20 Hz` D-term LPF) at `250 Hz` (`DT = 0.004`, `LOOP_INTERVAL_US = 4000`) in a non-blocking loop.
  - Outputs `250 Hz` `12-bit` PWM for SimonK BLDC ESCs (`1000..2000 us` -> duty `1024..2048`) on pins `M1 = GPIO 14` (FL), `M2 = GPIO 27` (BL), `M3 = GPIO 25` (BR), `M4 = GPIO 26` (FR).
  - Toggle `ENABLE_ESC_CALIBRATION` (`true`/`false`) in `src/main.cpp` to run the `2000 us` -> `1000 us` ESC calibration step during `setup()` (remove propellers first).
  - Startup motor confirmation (`ENABLE_STARTUP_MOTOR_TEST = true`) briefly spins `FL (M1) -> BL (M2) -> BR (M3) -> FR (M4)` after sensor calibration, followed by a double short LED blink (`GPIO 2`) confirming startup complete.
  - Blackbox logger ([include/blackbox.h](include/blackbox.h), [src/blackbox.cpp](src/blackbox.cpp)) records at `25 Hz` into a `1536`-frame (~`61.4 s` / 1 min) RAM ring buffer while armed and saves to a `2.0 MB` LittleFS partition ([partitions.csv](partitions.csv), `/blackbox.bin`) on disarm. Serial commands: `b` (status), `l` (toggle manual log), `d` (dump CSV), `c` (clear).
  - Prints Kalman altitude/velocity (`Alt`, `Vel`), angles (`Ang`), gyro rates (`Rate`), PID outputs (`ORoll`, `OPitch`, `OYaw`), `M1..M4` 12-bit PWM duties, and Wi-Fi status to Serial Monitor (`115200` baud) every `100 ms`.
