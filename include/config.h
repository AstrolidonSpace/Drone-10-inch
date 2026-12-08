#pragma once

#include <Arduino.h>
#include <IPAddress.h>

namespace DroneConfig {

// Step 1: Wi-Fi SoftAP + UDP CRTP Link (extracted from Drone project)
constexpr char WIFI_SSID[] = "ESP-DRONE_F09E9E21DB55";
constexpr char WIFI_PASSWORD[] = "12345678";
const IPAddress WIFI_AP_IP(192, 168, 43, 42);
const IPAddress WIFI_SUBNET(255, 255, 255, 0);

constexpr uint16_t UDP_PORT = 2390;
constexpr size_t UDP_BUFFER_SIZE = 31;

// Link & Serial Monitor settings
constexpr uint8_t STATUS_LED_PIN = 2;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr unsigned long DISCONNECTION_TIMEOUT_MS = 800;
constexpr unsigned long TELEMETRY_PRINT_INTERVAL_MS = 100;

}  // namespace DroneConfig
