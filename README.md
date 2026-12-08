# Drone Step-by-Step (ESP32 + PlatformIO)

Modular ESP32 flight controller built step by step, starting from the Wi-Fi CRTP-over-UDP control link extracted from `Drone`.

## Step 1: Wi-Fi Control Link & Serial Monitor Test (Current)

- **Wi-Fi SoftAP**:
  - SSID: `ESP-DRONE_F09E9E21DB55`
  - Password: `12345678`
  - IP: `192.168.43.42`
  - UDP Port: `2390`
- **Protocol**: CRTP-over-UDP (`port == 0x03` or `port == 0x07 && channel == 0` for `roll`, `pitch`, `yaw`, `thrust`; `port == 0x07 && channel == 1` for meta stop command).
- **Failsafe**: Zeroes setpoints and turns off status LED (`GPIO 2`) if no setpoint packet arrives within `800 ms` or on stop command.
- **Serial Monitor (`115200` baud)**:
  - Prints decoded `Roll`, `Pitch`, `Yaw`, `Thrust` (raw & `%`), packet rate (`Hz`), and connected station count (`STA`) at 10 Hz when active, or waiting status every 2 s when idle.
  - Interactive Serial commands:
    - `h` — Show help
    - `s` — Print Wi-Fi AP and link status
    - `p` — Toggle live 10 Hz control print stream
    - `v` — Toggle raw UDP hex packet dump
    - `r` — Reset packet counters

## PC UDP Test Helper (Optional)

If you want to test Wi-Fi control from a PC connected to `ESP-DRONE_F09E9E21DB55` without the mobile app, run:

```bash
python tools/test_udp_sender.py
```

## Planned Next Steps

- **Step 2**: MPU6050 I2C IMU read & calibration + Serial verification
- **Step 3**: Attitude estimation / PID control loop (dry run via Serial Monitor)
- **Step 4**: Motor mixer + LEDC PWM output & arming safety checks
