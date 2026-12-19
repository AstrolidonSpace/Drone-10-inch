#pragma once

#include <Arduino.h>

/**
 * @brief Packed binary flight telemetry frame stored by the Blackbox logger.
 */
struct __attribute__((packed)) BlackboxFrame {
  uint32_t timestampMs;
  int16_t angRoll_x100;
  int16_t angPitch_x100;
  int16_t rateRoll_x10;
  int16_t ratePitch_x10;
  int16_t rateYaw_x10;
  int16_t setRoll_x10;
  int16_t setPitch_x10;
  int16_t setYaw_x10;
  int16_t pidRoll_x10;
  int16_t pidPitch_x10;
  int16_t pidYaw_x10;
  int16_t altCm;
  int16_t velCmS;
  uint16_t thrustUs;
  uint16_t m1;
  uint16_t m2;
  uint16_t m3;
  uint16_t m4;
  uint8_t flags;
};

/**
 * @brief Non-blocking RAM ring-buffer Blackbox logger backed by ESP32 LittleFS.
 *
 * Buffers frames in RAM while armed (zero Flash stalls in the 250 Hz loop)
 * and flushes them to /blackbox.bin on disarm or manual stop.
 */
class BlackboxLogger {
 public:
  static constexpr size_t kBufferCapacity = 1024; // ~43 KB RAM -> ~20.5 s at 50 Hz
  static constexpr uint8_t kLogDivider = 5;     // Log every 5th 250 Hz loop (50 Hz)

  bool begin();

  void update(bool armed,
              float angRoll,
              float angPitch,
              float rateRoll,
              float ratePitch,
              float rateYaw,
              float setRoll,
              float setPitch,
              float setYaw,
              float pidRoll,
              float pidPitch,
              float pidYaw,
              float altCm,
              float velCmS,
              float thrustUs,
              uint16_t m1,
              uint16_t m2,
              uint16_t m3,
              uint16_t m4,
              bool linkConnected,
              bool angleMode,
              bool bmeReady);

  void handleSerial(bool armed);
  void printStatus() const;
  void dumpCsv() const;
  void clearLog();
  bool flushToFlash();

  bool isRecording() const { return armedRecording_ || manualRecording_; }

 private:
  static constexpr const char* kLogFilePath = "/blackbox.bin";
  static constexpr uint32_t kMagic = 0x42425831; // "BBX1"

  BlackboxFrame buffer_[kBufferCapacity] = {};
  size_t head_ = 0;
  size_t count_ = 0;
  uint8_t dividerCounter_ = 0;
  uint32_t totalLogged_ = 0;

  bool fsReady_ = false;
  bool armedRecording_ = false;
  bool manualRecording_ = false;

  void pushFrame(const BlackboxFrame& frame);
  static int16_t clampScale(float value, float scale);
};
