#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>

// Wi-Fi AP settings
const char *ssid = "ESP-DRONE_F09E9E21DB55";
const char *password = "12345678";
const IPAddress apIP(192, 168, 43, 42);

// UDP settings (Core 0)
const int udpPort = 2390;
WiFiUDP udp;
byte udpBuffer[31];
unsigned long lastPacketTime = 0;
const unsigned long disconnectionTimeout = 800;

// Shared control data (written by Core 0, read by Core 1)
portMUX_TYPE inputMux = portMUX_INITIALIZER_UNLOCKED;
float sharedRoll = 0, sharedPitch = 0, sharedYaw = 0;
uint16_t sharedThrust = 0;
bool sharedConnected = false;

// Core 1 control variables (ready for IMU, sensor fusion, PID, and flight logic)
float Input_Roll = 0, Input_Pitch = 0, Input_Yaw = 0;
uint16_t thrust = 0;
bool linkConnected = false;
unsigned long lastPrintTime = 0;

// IMU & Kalman variables (from Drone_FC_2.5 esp32-devmodule)
float RateRoll, RatePitch, RateYaw;
float RateCalibrationRoll, RateCalibrationPitch, RateCalibrationYaw;
int RateCalibrationNumber;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;
uint32_t LoopTimer = 0;
const float DT = 0.004f;
const uint32_t LOOP_INTERVAL_US = 4000; // 250 Hz non-blocking loop interval
float KalmanAngleRoll = 0, KalmanUncertaintyAngleRoll = 2 * 2;
float KalmanAnglePitch = 0, KalmanUncertaintyAnglePitch = 2 * 2;
float Kalman1DOutput[] = {0, 0};

// setpoint_t structure
typedef struct {
  float roll;
  float pitch;
  float yaw;
  uint16_t thrust;
} setpoint_t;

// meta command enum
enum metaCommand_e {
  metaNotifySetpointsStop = 0,
  nMetaCommands,
};

void setSharedInputs(float roll, float pitch, float yaw, uint16_t throttle, bool connected) {
  portENTER_CRITICAL(&inputMux);
  sharedRoll = roll;
  sharedPitch = pitch;
  sharedYaw = yaw;
  sharedThrust = throttle;
  sharedConnected = connected;
  portEXIT_CRITICAL(&inputMux);
}

// Call this on Core 1 to safely read the latest wireless inputs
void getControlInputs(float &roll, float &pitch, float &yaw, uint16_t &throttle, bool &connected) {
  portENTER_CRITICAL(&inputMux);
  roll = sharedRoll;
  pitch = sharedPitch;
  yaw = sharedYaw;
  throttle = sharedThrust;
  connected = sharedConnected;
  portEXIT_CRITICAL(&inputMux);
}

// decoder function
void notifySetpointsStopDecoder(const void *data, size_t datalen) {
  Serial.println("Stop command received");
  setSharedInputs(0, 0, 0, 0, false);
}

// meta command decoder array
typedef void (*metaCommandDecoder_t)(const void *data, size_t datalen);
const static metaCommandDecoder_t metaCommandDecoders[] = {
  [metaNotifySetpointsStop] = notifySetpointsStopDecoder,
};

// setpoint decoding function
void crtpCommanderGenericDecodeSetpoint(setpoint_t *setpoint, byte *data) {
  memcpy(&setpoint->roll, data, 4);
  memcpy(&setpoint->pitch, data + 4, 4);
  memcpy(&setpoint->yaw, data + 8, 4);
  memcpy(&setpoint->thrust, data + 12, 2);
  setpoint->pitch *= -1;
}

void setupWiFi() {
  WiFi.softAPConfig(apIP, apIP, IPAddress(255, 255, 255, 0));
  WiFi.softAP(ssid, password);
  Serial.print("AP IP address: ");
  Serial.println(WiFi.softAPIP());
  udp.begin(udpPort);
}

void processUdpData() {
  int packetSize = udp.parsePacket();
  if (packetSize >= 1) {
    if (packetSize > (int)sizeof(udpBuffer)) {
      packetSize = sizeof(udpBuffer);
    }
    udp.read(udpBuffer, packetSize);

    byte header = udpBuffer[0];
    byte port = (header >> 4) & 0x0F;
    byte channel = header & 0x03;

    if (port == 0x03 || (port == 0x07 && channel == 0)) { // CRTP_PORT_SETPOINT or GENERIC setpoint
      if (packetSize < 15) {
        return;
      }

      setpoint_t setpoint;
      crtpCommanderGenericDecodeSetpoint(&setpoint, &udpBuffer[1]);

      setSharedInputs(setpoint.roll, setpoint.pitch, setpoint.yaw, setpoint.thrust, true);
      lastPacketTime = millis();
    } else if (port == 0x07 && channel == 1) { // META_COMMAND_CHANNEL
      Serial.println("connection Lost");
      if (packetSize >= 2) {
        uint8_t metaCmd = udpBuffer[1];
        if (metaCmd < nMetaCommands && (metaCommandDecoders[metaCmd] != NULL)) {
          metaCommandDecoders[metaCmd](&udpBuffer[2], packetSize - 2);
        }
      }
    }
  }
}

void kalman_1d(float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {
  KalmanState = KalmanState + DT * KalmanInput;
  KalmanUncertainty = KalmanUncertainty + DT * DT * 4 * 4;
  float KalmanGain = KalmanUncertainty * 1 / (1 * KalmanUncertainty + 3 * 3);
  KalmanState = KalmanState + KalmanGain * (KalmanMeasurement - KalmanState);
  KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;
  Kalman1DOutput[0] = KalmanState;
  Kalman1DOutput[1] = KalmanUncertainty;
}

void gyro_signals() {
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x05);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();
  Wire.beginTransmission(0x68);
  Wire.write(0x1B);
  Wire.write(0x8);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68, 6);
  int16_t GyroX = Wire.read() << 8 | Wire.read();
  int16_t GyroY = Wire.read() << 8 | Wire.read();
  int16_t GyroZ = Wire.read() << 8 | Wire.read();
  RateRoll = (float)GyroX / 65.5;
  RatePitch = (float)GyroY / 65.5;
  RateYaw = (float)GyroZ / 65.5;
  AccX = (float)AccXLSB / 4096 - 0.02;
  AccY = (float)AccYLSB / 4096 - 0.01;
  AccZ = (float)AccZLSB / 4096 - 0.03;
  AngleRoll = atan(AccY / sqrt(AccX * AccX + AccZ * AccZ)) * 1 / (3.142 / 180);
  AnglePitch = -atan(AccX / sqrt(AccY * AccY + AccZ * AccZ)) * 1 / (3.142 / 180);
}

void initialiseIMU(int time) {
  Wire.begin(); // Default ESP32 I2C: SDA = GPIO 21, SCL = GPIO 22
  Wire.setClock(400000);
  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  for (RateCalibrationNumber = 0; RateCalibrationNumber < time; RateCalibrationNumber++) {
    gyro_signals();
    RateCalibrationRoll += RateRoll;
    RateCalibrationPitch += RatePitch;
    RateCalibrationYaw += RateYaw;
    delay(1);
  }
  RateCalibrationRoll /= time;
  RateCalibrationPitch /= time;
  RateCalibrationYaw /= time;
}

// Core 0 task: handles wireless UDP control link unrestricted by Core 1 flight logic
void wifiControlTask(void *parameter) {
  for (;;) {
    processUdpData();

    if (millis() - lastPacketTime > disconnectionTimeout) {
      setSharedInputs(0, 0, 0, 0, false);
      digitalWrite(2, LOW);
    } else {
      digitalWrite(2, HIGH);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);

  setupWiFi();

  // Pin wireless control link to Core 0; Arduino loop() runs on Core 1
  xTaskCreatePinnedToCore(
      wifiControlTask,
      "WiFiControlTask",
      4096,
      NULL,
      1,
      NULL,
      0);

  Serial.println("Calibrating IMU...");
  initialiseIMU(2000);
  Serial.printf("Wi-Fi link on Core 0 | IMU + Flight loop (250 Hz) on Core %d\n", xPortGetCoreID());

  LoopTimer = micros();
}

// Core 1 loop: non-blocking 250 Hz IMU + sensor fusion, plus easy access to Wi-Fi control inputs
void loop() {
  getControlInputs(Input_Roll, Input_Pitch, Input_Yaw, thrust, linkConnected);

  uint32_t currentMicros = micros();
  if (currentMicros - LoopTimer >= LOOP_INTERVAL_US) {
    LoopTimer = currentMicros;

    gyro_signals();
    RateRoll -= RateCalibrationRoll;
    RatePitch -= RateCalibrationPitch;
    RateYaw -= RateCalibrationYaw;

    kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
    KalmanAngleRoll = Kalman1DOutput[0];
    KalmanUncertaintyAngleRoll = Kalman1DOutput[1];
    kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
    KalmanAnglePitch = Kalman1DOutput[0];
    KalmanUncertaintyAnglePitch = Kalman1DOutput[1];
  }

  unsigned long currentMillis = millis();
  if (currentMillis - lastPrintTime >= 100) {
    lastPrintTime = currentMillis;
    Serial.printf(
        "IMU Roll: %6.2f Pitch: %6.2f | Gyro(R/P/Y): %6.2f %6.2f %6.2f || WiFi[%s] R: %.2f P: %.2f Y: %.2f T: %u\n",
        KalmanAngleRoll,
        KalmanAnglePitch,
        RateRoll,
        RatePitch,
        RateYaw,
        linkConnected ? "ON" : "OFF",
        Input_Roll,
        Input_Pitch,
        Input_Yaw,
        thrust);
  }
}
