#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "config.h"

/**
 * @brief Decoded CRTP flight setpoint received over Wi-Fi UDP.
 */
struct ControlSetpoint {
  float roll = 0.0f;
  float pitch = 0.0f;
  float yaw = 0.0f;
  uint16_t thrust = 0;
  float thrustPercent = 0.0f;
};

/**
 * @brief Link status and diagnostic counters for Serial Monitor verification.
 */
struct WifiLinkStats {
  bool connected = false;
  bool stopCommanded = false;
  uint8_t connectedStations = 0;
  uint32_t totalPackets = 0;
  uint32_t setpointPackets = 0;
  uint32_t metaPackets = 0;
  uint32_t unknownPackets = 0;
  uint32_t malformedPackets = 0;
  uint32_t packetsPerSecond = 0;
  unsigned long lastPacketTimeMs = 0;
  IPAddress lastRemoteIP;
  uint16_t lastRemotePort = 0;
};

/**
 * @brief Manages the ESP32 Wi-Fi Access Point and CRTP-over-UDP control link.
 */
class WifiLink {
 public:
  void begin();
  void update();

  const ControlSetpoint& setpoint() const { return setpoint_; }
  const WifiLinkStats& stats() const { return stats_; }

  bool isConnected() const { return stats_.connected; }
  void setVerboseLogging(bool enabled) { verboseLogging_ = enabled; }
  bool isVerboseLogging() const { return verboseLogging_; }
  void resetStats();

 private:
  enum MetaCommand : uint8_t {
    kMetaNotifySetpointsStop = 0,
    kMetaCommandCount,
  };

  static constexpr uint8_t kCrtpPortSetpoint = 0x03;
  static constexpr uint8_t kCrtpPortSetpointGeneric = 0x07;
  static constexpr uint8_t kCrtpChannelGenericSetpoint = 0x00;
  static constexpr uint8_t kCrtpChannelMetaCommand = 0x01;
  static constexpr size_t kSetpointPayloadSize = 14;  // 3 * float + uint16_t

  WiFiUDP udp_;
  byte udpBuffer_[DroneConfig::UDP_BUFFER_SIZE] = {};
  ControlSetpoint setpoint_;
  WifiLinkStats stats_;

  bool verboseLogging_ = false;
  uint32_t rateWindowPackets_ = 0;
  unsigned long rateWindowStartMs_ = 0;

  void handlePacket(int packetSize);
  void decodeSetpoint(const byte* data);
  void handleMetaCommand(const byte* data, size_t datalen);
  void clearSetpoint();
  void logRawPacket(int packetSize) const;
};
