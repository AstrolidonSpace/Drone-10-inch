#include "blackbox.h"

#include <LittleFS.h>
#include <math.h>

namespace {

struct __attribute__((packed)) BlackboxFileHeader {
  uint32_t magic;
  uint16_t frameSize;
  uint16_t reserved;
};

}  // namespace

bool BlackboxLogger::begin() {
  fsReady_ = LittleFS.begin(true);
  if (!fsReady_) {
    Serial.println("[BLACKBOX] LittleFS mount failed!");
    return false;
  }

  Serial.printf("[BLACKBOX] LittleFS ready (%u / %u bytes used)\n",
                static_cast<unsigned>(LittleFS.usedBytes()),
                static_cast<unsigned>(LittleFS.totalBytes()));
  Serial.println("[BLACKBOX] Serial cmds: [b] status, [l] toggle log, [d] dump CSV, [c] clear");
  return true;
}

int16_t BlackboxLogger::clampScale(float value, float scale) {
  const float scaled = roundf(value * scale);
  if (scaled >= 32767.0f) {
    return 32767;
  }
  if (scaled <= -32768.0f) {
    return -32768;
  }
  return static_cast<int16_t>(scaled);
}

void BlackboxLogger::pushFrame(const BlackboxFrame& frame) {
  buffer_[head_] = frame;
  head_ = (head_ + 1) % kBufferCapacity;
  if (count_ < kBufferCapacity) {
    count_++;
  }
  totalLogged_++;
}

void BlackboxLogger::update(bool armed,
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
                            bool bmeReady) {
  const bool prevRecording = isRecording();
  armedRecording_ = armed;
  const bool nowRecording = isRecording();

  if (!prevRecording && nowRecording) {
    head_ = 0;
    count_ = 0;
    dividerCounter_ = 0;
    totalLogged_ = 0;
  }

  if (prevRecording && !nowRecording) {
    flushToFlash();
    return;
  }

  if (!nowRecording) {
    return;
  }

  if (++dividerCounter_ < kLogDivider) {
    return;
  }
  dividerCounter_ = 0;

  BlackboxFrame frame{};
  frame.timestampMs = millis();
  frame.angRoll_x100 = clampScale(angRoll, 100.0f);
  frame.angPitch_x100 = clampScale(angPitch, 100.0f);
  frame.rateRoll_x10 = clampScale(rateRoll, 10.0f);
  frame.ratePitch_x10 = clampScale(ratePitch, 10.0f);
  frame.rateYaw_x10 = clampScale(rateYaw, 10.0f);
  frame.setRoll_x10 = clampScale(setRoll, 10.0f);
  frame.setPitch_x10 = clampScale(setPitch, 10.0f);
  frame.setYaw_x10 = clampScale(setYaw, 10.0f);
  frame.pidRoll_x10 = clampScale(pidRoll, 10.0f);
  frame.pidPitch_x10 = clampScale(pidPitch, 10.0f);
  frame.pidYaw_x10 = clampScale(pidYaw, 10.0f);
  frame.altCm = clampScale(altCm, 1.0f);
  frame.velCmS = clampScale(velCmS, 1.0f);
  frame.thrustUs = static_cast<uint16_t>(constrain(roundf(thrustUs), 0.0f, 65535.0f));
  frame.m1 = m1;
  frame.m2 = m2;
  frame.m3 = m3;
  frame.m4 = m4;
  frame.flags = (linkConnected ? 0x01 : 0x00) |
                (angleMode ? 0x02 : 0x00) |
                (bmeReady ? 0x04 : 0x00) |
                (armed ? 0x08 : 0x00);

  pushFrame(frame);
}

bool BlackboxLogger::flushToFlash() {
  if (!fsReady_ || count_ == 0) {
    return false;
  }

  File file = LittleFS.open(kLogFilePath, FILE_WRITE);
  if (!file) {
    Serial.println("[BLACKBOX] Failed to open log file for writing");
    return false;
  }

  BlackboxFileHeader header{kMagic, sizeof(BlackboxFrame), 0};
  file.write(reinterpret_cast<const uint8_t*>(&header), sizeof(header));

  const size_t start = (count_ == kBufferCapacity) ? head_ : 0;
  for (size_t i = 0; i < count_; i++) {
    const size_t idx = (start + i) % kBufferCapacity;
    file.write(reinterpret_cast<const uint8_t*>(&buffer_[idx]), sizeof(BlackboxFrame));
  }

  const size_t savedFrames = count_;
  file.close();
  count_ = 0;
  head_ = 0;

  Serial.printf("[BLACKBOX] Saved %u frames (%u total captured) to %s\n",
                static_cast<unsigned>(savedFrames),
                static_cast<unsigned>(totalLogged_),
                kLogFilePath);
  return true;
}

void BlackboxLogger::printStatus() const {
  size_t fileBytes = 0;
  size_t fileFrames = 0;
  if (fsReady_ && LittleFS.exists(kLogFilePath)) {
    File file = LittleFS.open(kLogFilePath, FILE_READ);
    if (file) {
      fileBytes = file.size();
      if (fileBytes >= sizeof(BlackboxFileHeader)) {
        fileFrames = (fileBytes - sizeof(BlackboxFileHeader)) / sizeof(BlackboxFrame);
      }
      file.close();
    }
  }

  Serial.printf(
      "[BLACKBOX] Recording:%s (armed=%s manual=%s) | RAM:%u/%u frames | Flash:%u frames (%u B)\n",
      isRecording() ? "ON" : "OFF",
      armedRecording_ ? "Y" : "N",
      manualRecording_ ? "Y" : "N",
      static_cast<unsigned>(count_),
      static_cast<unsigned>(kBufferCapacity),
      static_cast<unsigned>(fileFrames),
      static_cast<unsigned>(fileBytes));
}

void BlackboxLogger::dumpCsv() const {
  if (!fsReady_ || !LittleFS.exists(kLogFilePath)) {
    Serial.println("[BLACKBOX] No saved log file found");
    return;
  }

  File file = LittleFS.open(kLogFilePath, FILE_READ);
  if (!file) {
    Serial.println("[BLACKBOX] Failed to open log file");
    return;
  }

  BlackboxFileHeader header{};
  if (file.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) != sizeof(header) ||
      header.magic != kMagic ||
      header.frameSize != sizeof(BlackboxFrame)) {
    Serial.println("[BLACKBOX] Invalid or incompatible log header");
    file.close();
    return;
  }

  Serial.println("--- BLACKBOX CSV BEGIN ---");
  Serial.println("time_ms,ang_roll,ang_pitch,rate_roll,rate_pitch,rate_yaw,set_roll,set_pitch,set_yaw,pid_roll,pid_pitch,pid_yaw,alt_m,vel_ms,thrust_us,m1,m2,m3,m4,flags");

  BlackboxFrame frame{};
  while (file.read(reinterpret_cast<uint8_t*>(&frame), sizeof(frame)) == sizeof(frame)) {
    Serial.printf(
        "%lu,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%u,%u,%u,%u,%u,%u\n",
        static_cast<unsigned long>(frame.timestampMs),
        frame.angRoll_x100 / 100.0f,
        frame.angPitch_x100 / 100.0f,
        frame.rateRoll_x10 / 10.0f,
        frame.ratePitch_x10 / 10.0f,
        frame.rateYaw_x10 / 10.0f,
        frame.setRoll_x10 / 10.0f,
        frame.setPitch_x10 / 10.0f,
        frame.setYaw_x10 / 10.0f,
        frame.pidRoll_x10 / 10.0f,
        frame.pidPitch_x10 / 10.0f,
        frame.pidYaw_x10 / 10.0f,
        frame.altCm / 100.0f,
        frame.velCmS / 100.0f,
        frame.thrustUs,
        frame.m1,
        frame.m2,
        frame.m3,
        frame.m4,
        frame.flags);
  }

  Serial.println("--- BLACKBOX CSV END ---");
  file.close();
}

void BlackboxLogger::clearLog() {
  head_ = 0;
  count_ = 0;
  totalLogged_ = 0;
  if (fsReady_ && LittleFS.exists(kLogFilePath)) {
    LittleFS.remove(kLogFilePath);
  }
  Serial.println("[BLACKBOX] Log cleared");
}

void BlackboxLogger::handleSerial(bool armed) {
  while (Serial.available() > 0) {
    const char cmd = static_cast<char>(Serial.read());
    if (cmd == '\r' || cmd == '\n' || cmd == ' ') {
      continue;
    }

    switch (cmd) {
      case 'b':
      case 'B':
        printStatus();
        break;
      case 'l':
      case 'L':
        manualRecording_ = !manualRecording_;
        Serial.printf("[BLACKBOX] Manual recording: %s\n", manualRecording_ ? "ON" : "OFF");
        if (!manualRecording_ && !armedRecording_) {
          flushToFlash();
        }
        break;
      case 'd':
      case 'D':
        if (armed) {
          Serial.println("[BLACKBOX] Disarm motors before dumping CSV");
        } else {
          if (count_ > 0) {
            flushToFlash();
          }
          dumpCsv();
        }
        break;
      case 'c':
      case 'C':
        if (armed) {
          Serial.println("[BLACKBOX] Disarm motors before clearing log");
        } else {
          clearLog();
        }
        break;
      default:
        break;
    }
  }
}
