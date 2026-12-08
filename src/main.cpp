#include <Arduino.h>

#include "config.h"
#include "wifi_link.h"

namespace {

WifiLink wifiLink;
unsigned long lastTelemetryPrintMs = 0;
bool liveStreamEnabled = true;

void printHelp() {
  Serial.println();
  Serial.println("--- Serial Monitor Commands ---");
  Serial.println("  h : Show this help");
  Serial.println("  s : Print Wi-Fi AP & link status");
  Serial.println("  p : Toggle live setpoint print stream (10 Hz)");
  Serial.println("  v : Toggle verbose raw UDP hex logging");
  Serial.println("  r : Reset packet counters");
  Serial.println("-------------------------------");
}

void printStatus() {
  const WifiLinkStats& st = wifiLink.stats();
  const ControlSetpoint& sp = wifiLink.setpoint();
  Serial.println();
  Serial.println("--- Wi-Fi Link Status ---");
  Serial.printf("SSID: %s | IP: %s | UDP Port: %u\n",
                DroneConfig::WIFI_SSID,
                WiFi.softAPIP().toString().c_str(),
                DroneConfig::UDP_PORT);
  Serial.printf("Stations: %u | Link: %s | Rate: %lu pkt/s\n",
                st.connectedStations,
                st.connected ? "CONNECTED" : "WAITING/TIMEOUT",
                static_cast<unsigned long>(st.packetsPerSecond));
  Serial.printf("Packets total=%lu setpoint=%lu meta=%lu unknown=%lu bad=%lu\n",
                static_cast<unsigned long>(st.totalPackets),
                static_cast<unsigned long>(st.setpointPackets),
                static_cast<unsigned long>(st.metaPackets),
                static_cast<unsigned long>(st.unknownPackets),
                static_cast<unsigned long>(st.malformedPackets));
  Serial.printf("Setpoint -> Roll: %.2f | Pitch: %.2f | Yaw: %.2f | Thrust: %u (%.1f%%)\n",
                sp.roll,
                sp.pitch,
                sp.yaw,
                sp.thrust,
                sp.thrustPercent);
  Serial.println("-------------------------");
}

void handleSerialCommands() {
  while (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == '\r' || cmd == '\n' || cmd == ' ') {
      continue;
    }

    switch (cmd) {
      case 'h':
      case 'H':
      case '?':
        printHelp();
        break;
      case 's':
      case 'S':
        printStatus();
        break;
      case 'p':
      case 'P':
        liveStreamEnabled = !liveStreamEnabled;
        Serial.printf("[CMD] Live print stream: %s\n",
                      liveStreamEnabled ? "ON" : "OFF");
        break;
      case 'v':
      case 'V':
        wifiLink.setVerboseLogging(!wifiLink.isVerboseLogging());
        Serial.printf("[CMD] Verbose raw UDP logging: %s\n",
                      wifiLink.isVerboseLogging() ? "ON" : "OFF");
        break;
      case 'r':
      case 'R':
        wifiLink.resetStats();
        Serial.println("[CMD] Packet stats reset");
        break;
      default:
        Serial.printf("[CMD] Unknown '%c' (send 'h' for help)\n", cmd);
        break;
    }
  }
}

void printTelemetryIfDue(unsigned long now) {
  if (!liveStreamEnabled) {
    return;
  }
  if (now - lastTelemetryPrintMs < DroneConfig::TELEMETRY_PRINT_INTERVAL_MS) {
    return;
  }
  lastTelemetryPrintMs = now;

  const WifiLinkStats& st = wifiLink.stats();
  const ControlSetpoint& sp = wifiLink.setpoint();

  if (st.connected) {
    Serial.printf(
        "[CTRL] Roll:%7.2f | Pitch:%7.2f | Yaw:%7.2f | Thrust:%5u (%5.1f%%) | %lu Hz | STA:%u\n",
        sp.roll,
        sp.pitch,
        sp.yaw,
        sp.thrust,
        sp.thrustPercent,
        static_cast<unsigned long>(st.packetsPerSecond),
        st.connectedStations);
  } else {
    static unsigned long lastWaitingPrintMs = 0;
    if (now - lastWaitingPrintMs >= 2000) {
      lastWaitingPrintMs = now;
      Serial.printf(
          "[WAIT] AP:%s (%s:%u) | STA:%u | TotalPkts:%lu\n",
          DroneConfig::WIFI_SSID,
          WiFi.softAPIP().toString().c_str(),
          DroneConfig::UDP_PORT,
          st.connectedStations,
          static_cast<unsigned long>(st.totalPackets));
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(DroneConfig::SERIAL_BAUD);
  delay(200);

  pinMode(DroneConfig::STATUS_LED_PIN, OUTPUT);
  digitalWrite(DroneConfig::STATUS_LED_PIN, LOW);

  wifiLink.begin();
  printHelp();
}

void loop() {
  wifiLink.update();
  digitalWrite(DroneConfig::STATUS_LED_PIN, wifiLink.isConnected() ? HIGH : LOW);

  handleSerialCommands();
  printTelemetryIfDue(millis());
}
