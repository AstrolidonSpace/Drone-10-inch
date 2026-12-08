#include "wifi_link.h"

#include <string.h>

void WifiLink::begin() {
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(DroneConfig::WIFI_AP_IP,
                    DroneConfig::WIFI_AP_IP,
                    DroneConfig::WIFI_SUBNET);
  const bool apStarted =
      WiFi.softAP(DroneConfig::WIFI_SSID, DroneConfig::WIFI_PASSWORD);

  Serial.println();
  Serial.println("=== Step 1: ESP32 Drone Wi-Fi Link ===");
  Serial.print("SoftAP Start: ");
  Serial.println(apStarted ? "OK" : "FAILED");
  Serial.print("SSID: ");
  Serial.println(DroneConfig::WIFI_SSID);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("UDP Port: ");
  Serial.println(DroneConfig::UDP_PORT);

  udp_.begin(DroneConfig::UDP_PORT);
  rateWindowStartMs_ = millis();
}

void WifiLink::update() {
  const unsigned long now = millis();

  while (true) {
    const int packetSize = udp_.parsePacket();
    if (packetSize <= 0) {
      break;
    }
    handlePacket(packetSize);
  }

  stats_.connectedStations = WiFi.softAPgetStationNum();

  if (now - rateWindowStartMs_ >= 1000) {
    stats_.packetsPerSecond = rateWindowPackets_;
    rateWindowPackets_ = 0;
    rateWindowStartMs_ = now;
  }

  const bool wasConnected = stats_.connected;
  const bool timedOut =
      (stats_.totalPackets == 0) ||
      (now - stats_.lastPacketTimeMs > DroneConfig::DISCONNECTION_TIMEOUT_MS);

  if (timedOut) {
    stats_.connected = false;
    clearSetpoint();
    if (wasConnected) {
      Serial.println("[LINK] Connection timeout (>800ms) -> Failsafe zeroed setpoints");
    }
  }
}

void WifiLink::resetStats() {
  stats_.totalPackets = 0;
  stats_.setpointPackets = 0;
  stats_.metaPackets = 0;
  stats_.unknownPackets = 0;
  stats_.malformedPackets = 0;
  stats_.packetsPerSecond = 0;
  rateWindowPackets_ = 0;
  rateWindowStartMs_ = millis();
}

void WifiLink::handlePacket(int packetSize) {
  const size_t readLen =
      min(static_cast<size_t>(packetSize), sizeof(udpBuffer_));
  const int bytesRead = udp_.read(udpBuffer_, readLen);

  // Drain any extra bytes if a sender sends more than UDP_BUFFER_SIZE.
  while (udp_.available() > 0) {
    udp_.read();
  }

  if (bytesRead <= 0) {
    return;
  }

  stats_.totalPackets++;
  rateWindowPackets_++;
  stats_.lastRemoteIP = udp_.remoteIP();
  stats_.lastRemotePort = udp_.remotePort();

  if (verboseLogging_) {
    logRawPacket(bytesRead);
  }

  const byte header = udpBuffer_[0];
  const byte port = (header >> 4) & 0x0F;
  const byte channel = header & 0x03;

  if (port == kCrtpPortSetpoint ||
      (port == kCrtpPortSetpointGeneric &&
       channel == kCrtpChannelGenericSetpoint)) {
    if (static_cast<size_t>(bytesRead) < 1 + kSetpointPayloadSize) {
      stats_.malformedPackets++;
      if (verboseLogging_) {
        Serial.printf("[WARN] Short setpoint packet (%d bytes)\n", bytesRead);
      }
      return;
    }

    decodeSetpoint(&udpBuffer_[1]);
    stats_.setpointPackets++;
    stats_.stopCommanded = false;
    stats_.lastPacketTimeMs = millis();

    if (!stats_.connected) {
      stats_.connected = true;
      Serial.print("[LINK] Control active from ");
      Serial.print(stats_.lastRemoteIP);
      Serial.print(":");
      Serial.println(stats_.lastRemotePort);
    }
    return;
  }

  if (port == kCrtpPortSetpointGeneric &&
      channel == kCrtpChannelMetaCommand) {
    stats_.metaPackets++;
    if (bytesRead >= 2) {
      handleMetaCommand(&udpBuffer_[1], static_cast<size_t>(bytesRead - 1));
    } else {
      stats_.malformedPackets++;
    }
    return;
  }

  stats_.unknownPackets++;
  if (verboseLogging_) {
    Serial.printf("[INFO] Unhandled CRTP packet port=0x%X ch=%u len=%d\n",
                  port, channel, bytesRead);
  }
}

void WifiLink::decodeSetpoint(const byte* data) {
  memcpy(&setpoint_.roll, data, 4);
  memcpy(&setpoint_.pitch, data + 4, 4);
  memcpy(&setpoint_.yaw, data + 8, 4);
  memcpy(&setpoint_.thrust, data + 12, 2);

  // Match Drone reference convention.
  setpoint_.pitch *= -1.0f;
  setpoint_.thrustPercent =
      (static_cast<float>(setpoint_.thrust) / 65535.0f) * 100.0f;
}

void WifiLink::handleMetaCommand(const byte* data, size_t datalen) {
  if (datalen == 0) {
    return;
  }

  const uint8_t metaCmd = data[0];
  if (metaCmd == kMetaNotifySetpointsStop) {
    Serial.println("[META] Stop command received -> Setpoints cleared");
    clearSetpoint();
    stats_.stopCommanded = true;
    stats_.connected = false;
  } else if (verboseLogging_) {
    Serial.printf("[META] Unknown meta command: %u\n", metaCmd);
  }
}

void WifiLink::clearSetpoint() {
  setpoint_.roll = 0.0f;
  setpoint_.pitch = 0.0f;
  setpoint_.yaw = 0.0f;
  setpoint_.thrust = 0;
  setpoint_.thrustPercent = 0.0f;
}

void WifiLink::logRawPacket(int packetSize) const {
  Serial.print("[RAW] len=");
  Serial.print(packetSize);
  Serial.print(" data=");
  for (int i = 0; i < packetSize; i++) {
    if (udpBuffer_[i] < 0x10) {
      Serial.print('0');
    }
    Serial.print(udpBuffer_[i], HEX);
    if (i + 1 < packetSize) {
      Serial.print(' ');
    }
  }
  Serial.println();
}
