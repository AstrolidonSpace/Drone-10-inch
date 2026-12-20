#include "blackbox.h"

#include <LittleFS.h>
#include <math.h>

namespace {

struct __attribute__((packed)) BlackboxFileHeader {
  uint32_t magic;
  uint16_t frameSize;
  uint16_t reserved;
};

const char kCsvHeader[] =
    "time_ms,ang_roll,ang_pitch,rate_roll,rate_pitch,rate_yaw,"
    "set_roll,set_pitch,set_yaw,pid_roll,pid_pitch,pid_yaw,"
    "alt_m,vel_ms,thrust_us,m1,m2,m3,m4,flags\n";

void serialChunkWriter(const char* chunk, void* /*ctx*/) {
  Serial.print(chunk);
}

}  // namespace

bool BlackboxLogger::begin() {
  fsReady_ = LittleFS.begin(true);
  if (!fsReady_) {
    Serial.println("[BLACKBOX] LittleFS mount failed!");
    return false;
  }

  refreshFlashFrameCount();
  Serial.printf("[BLACKBOX] LittleFS ready (%u / %u bytes used, %u saved frames)\n",
                static_cast<unsigned>(LittleFS.usedBytes()),
                static_cast<unsigned>(LittleFS.totalBytes()),
                static_cast<unsigned>(flashFrames_));
  Serial.println("[BLACKBOX] Serial cmds: [b] status, [l] toggle log, [d] dump CSV, [c] clear");
  return true;
}

void BlackboxLogger::refreshFlashFrameCount() {
  flashFrames_ = 0;
  if (!fsReady_ || !LittleFS.exists(kLogFilePath)) {
    return;
  }

  File file = LittleFS.open(kLogFilePath, FILE_READ);
  if (!file) {
    return;
  }

  const size_t fileBytes = file.size();
  if (fileBytes >= sizeof(BlackboxFileHeader)) {
    flashFrames_ = (fileBytes - sizeof(BlackboxFileHeader)) / sizeof(BlackboxFrame);
  }
  file.close();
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
    count_ = count_ + 1;
  }
  totalLogged_++;
}

void BlackboxLogger::formatCsvRow(const BlackboxFrame& frame, char* out, size_t outSize) {
  snprintf(
      out,
      outSize,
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
  const bool nowRecording = armed || manualRecording_;
  armedRecording_ = armed;

  if (!wasRecording_ && nowRecording) {
    head_ = 0;
    count_ = 0;
    dividerCounter_ = 0;
    totalLogged_ = 0;
  }

  if (wasRecording_ && !nowRecording) {
    flushToFlash();
    wasRecording_ = nowRecording;
    return;
  }

  wasRecording_ = nowRecording;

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

  const size_t savedFrames = count_;
  const size_t start = (savedFrames == kBufferCapacity) ? head_ : 0;
  for (size_t i = 0; i < savedFrames; i++) {
    const size_t idx = (start + i) % kBufferCapacity;
    file.write(reinterpret_cast<const uint8_t*>(&buffer_[idx]), sizeof(BlackboxFrame));
  }

  file.close();
  count_ = 0;
  head_ = 0;
  flashFrames_ = savedFrames;

  Serial.printf("[BLACKBOX] Saved %u frames (%u total captured) to %s\n",
                static_cast<unsigned>(savedFrames),
                static_cast<unsigned>(totalLogged_),
                kLogFilePath);
  return true;
}

void BlackboxLogger::printStatus() const {
  Serial.printf(
      "[BLACKBOX] Recording:%s (armed=%s manual=%s) | RAM:%u/%u frames | Flash:%u frames\n",
      isRecording() ? "ON" : "OFF",
      armedRecording_ ? "Y" : "N",
      manualRecording_ ? "Y" : "N",
      static_cast<unsigned>(count_),
      static_cast<unsigned>(kBufferCapacity),
      static_cast<unsigned>(flashFrames_));
}

bool BlackboxLogger::streamCsv(void (*writeFn)(const char* chunk, void* ctx), void* ctx) {
  if (!fsReady_ || !LittleFS.exists(kLogFilePath)) {
    return false;
  }

  File file = LittleFS.open(kLogFilePath, FILE_READ);
  if (!file) {
    return false;
  }

  BlackboxFileHeader header{};
  if (file.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) != sizeof(header) ||
      header.magic != kMagic ||
      header.frameSize != sizeof(BlackboxFrame)) {
    file.close();
    return false;
  }

  writeFn(kCsvHeader, ctx);

  BlackboxFrame frame{};
  char line[192];
  while (file.read(reinterpret_cast<uint8_t*>(&frame), sizeof(frame)) == sizeof(frame)) {
    formatCsvRow(frame, line, sizeof(line));
    writeFn(line, ctx);
  }

  file.close();
  return true;
}

void BlackboxLogger::dumpCsv() {
  if (!fsReady_ || !LittleFS.exists(kLogFilePath)) {
    Serial.println("[BLACKBOX] No saved log file found");
    return;
  }

  Serial.println("--- BLACKBOX CSV BEGIN ---");
  if (!streamCsv(serialChunkWriter, nullptr)) {
    Serial.println("[BLACKBOX] Failed to read or invalid log header");
  }
  Serial.println("--- BLACKBOX CSV END ---");
}

void BlackboxLogger::clearLog() {
  head_ = 0;
  count_ = 0;
  totalLogged_ = 0;
  flashFrames_ = 0;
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
          if (count_ > 0 && !isRecording()) {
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
