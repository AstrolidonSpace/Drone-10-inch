#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>
#include "esp32-hal-ledc.h"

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

// I2C pins
const uint8_t I2C_SDA_PIN = 21;
const uint8_t I2C_SCL_PIN = 22;

// SimonK BLDC ESC PWM settings: 250 Hz (4000 us period), 12-bit (0..4095)
const uint8_t M1_PIN = 14; // Front Left
const uint8_t M2_PIN = 27; // Back Left
const uint8_t M3_PIN = 25; // Back Right
const uint8_t M4_PIN = 26; // Front Right
const uint16_t PWM_FREQUENCY = 250;
const uint8_t PWM_BIT_RATE = 12;
const float PWM_PERIOD_US = 4000.0f;
const float PWM_MAX_DUTY = 4095.0f;
const float ESC_MIN_PULSE_US = 1000.0f;
const float ESC_MAX_PULSE_US = 2000.0f;
const uint16_t ESC_MIN_DUTY = 1024; // round(1000 / 4000 * 4095)
const uint16_t ESC_MAX_DUTY = 2048; // round(2000 / 4000 * 4095)

// Toggle ESC calibration on boot (REMOVE PROPELLERS before setting to true)
const bool ENABLE_ESC_CALIBRATION = false;

// Flight mode: true = Angle (self-leveling) mode, false = Acro (rate) mode
const bool ANGLE_MODE = true;

struct MotorChannel {
  uint8_t pin;
  uint8_t ledcChannel;
};

const MotorChannel motorChannels[4] = {
  {M1_PIN, 0},
  {M2_PIN, 1},
  {M3_PIN, 2},
  {M4_PIN, 3},
};

// Core 1 control variables
float Input_Roll = 0, Input_Pitch = 0, Input_Yaw = 0;
uint16_t thrust = 0;
float input_thrust = ESC_MIN_PULSE_US; // Throttle in microseconds (1000..2000 us)
uint16_t M1 = ESC_MIN_DUTY, M2 = ESC_MIN_DUTY, M3 = ESC_MIN_DUTY, M4 = ESC_MIN_DUTY;
bool linkConnected = false;
unsigned long lastPrintTime = 0;
unsigned long ThrustZeroTime = 0;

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

// Outer PID (Angle mode) variables — F450 + A2212 1000kV + 10" plastic props
float P_AngleRoll = 2.00, P_AnglePitch = 2.00;
float I_AngleRoll = 0.00, I_AnglePitch = 0.00;
float D_AngleRoll = 0.00, D_AnglePitch = 0.00;
float I_Anglemax = 400.0, I_Anglemin = -400.0;
float PEAR = 0, PEAP = 0;
float PIAR = 0, PIAP = 0;
float EAR = 0, EAP = 0;

// Inner PID (Rate) variables — F450 + A2212 1000kV + 10" plastic props (output in us)
float P_RateRoll = 0.60, P_RatePitch = 0.60, P_RateYaw = 2.00;
float I_RateRoll = 2.50, I_RatePitch = 2.50, I_RateYaw = 8.00;
float D_RateRoll = 0.025, D_RatePitch = 0.025, D_RateYaw = 0.00;
float I_Ratemax = 150.0, I_Ratemin = -150.0;
float V_max = 400.0, V_min = -400.0;
float PERR = 0, PERP = 0, PERY = 0;
float PIRR = 0, PIRP = 0, PIRY = 0;
float ERR = 0, ERP = 0, ERY = 0;
float ORoll = 0, OPitch = 0, OYaw = 0;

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

uint16_t pulseUsToDuty(float pulseUs) {
  float clampedUs = constrain(pulseUs, ESC_MIN_PULSE_US, ESC_MAX_PULSE_US);
  return (uint16_t)round(clampedUs * PWM_MAX_DUTY / PWM_PERIOD_US);
}

void initMotorPwm() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcSetClockSource(LEDC_USE_APB_CLK);
  for (const auto &motor : motorChannels) {
    ledcAttach(motor.pin, PWM_FREQUENCY, PWM_BIT_RATE);
  }
#else
  for (const auto &motor : motorChannels) {
    ledcSetup(motor.ledcChannel, PWM_FREQUENCY, PWM_BIT_RATE);
    ledcAttachPin(motor.pin, motor.ledcChannel);
  }
#endif
}

void writeMotors(uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4) {
  const uint16_t duties[4] = {m1, m2, m3, m4};
  for (uint8_t i = 0; i < 4; i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(motorChannels[i].pin, duties[i]);
#else
    ledcWrite(motorChannels[i].ledcChannel, duties[i]);
#endif
  }
}

void calibrateESCs() {
  Serial.println("=== ESC Calibration ===");
  Serial.println("Step 1: Sending MAX throttle (2000 us)...");
  writeMotors(ESC_MAX_DUTY, ESC_MAX_DUTY, ESC_MAX_DUTY, ESC_MAX_DUTY);
  delay(3000);

  Serial.println("Step 2: Sending MIN throttle (1000 us)...");
  writeMotors(ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY);
  delay(3000);

  Serial.println("ESC Calibration Done!");
}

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
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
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

void pid_equation(float Error, float P, float I, float D, float I_min, float I_max, float *PrevError, float *PrevItem, float *Output) {
  float Pterm = P * Error;
  *PrevItem += I * (Error + *PrevError) * DT / 2;
  *PrevItem = constrain(*PrevItem, I_min, I_max);
  float Dterm = D * (Error - *PrevError) / DT;
  *Output = Pterm + *PrevItem + Dterm;
  *Output = constrain(*Output, V_min, V_max);
  *PrevError = Error;
}

void reset_pid() {
  PERR = PERP = PERY = PIRR = PIRP = PIRY = 0;
  PEAR = PEAP = PIAR = PIAP = 0;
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

  // Initialize 250 Hz 12-bit PWM and optionally calibrate SimonK ESCs
  initMotorPwm();
  if (ENABLE_ESC_CALIBRATION) {
    calibrateESCs();
  } else {
    writeMotors(ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY);
  }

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
  Serial.printf("Wi-Fi link on Core 0 | IMU + %s PID + 250Hz 12-bit ESC PWM on Core %d\n",
                ANGLE_MODE ? "Angle" : "Acro",
                xPortGetCoreID());

  ThrustZeroTime = millis();
  LoopTimer = micros();
}

// Core 1 loop: non-blocking 250 Hz IMU, sensor fusion, Angle/Rate PID, and SimonK ESC PWM output
void loop() {
  getControlInputs(Input_Roll, Input_Pitch, Input_Yaw, thrust, linkConnected);

  uint32_t currentMicros = micros();
  unsigned long currentMillis = millis();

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

    if (!linkConnected) {
      input_thrust = ESC_MIN_PULSE_US;
      EAR = EAP = 0;
      ORoll = OPitch = OYaw = 0;
      M1 = M2 = M3 = M4 = ESC_MIN_DUTY;
      reset_pid();
    } else {
      // Scale thrust (0..65535) to SimonK ESC pulse width (1000..2000 us)
      input_thrust = ESC_MIN_PULSE_US + ((float)thrust * 1000.0f / 65535.0f);

      if (input_thrust >= 1010.0f) {
        ThrustZeroTime = currentMillis;
      } else {
        M1 = M2 = M3 = M4 = ESC_MIN_DUTY;
      }

      if (currentMillis - ThrustZeroTime > 2000) {
        EAR = EAP = 0;
        ORoll = OPitch = OYaw = 0;
        M1 = M2 = M3 = M4 = ESC_MIN_DUTY;
        reset_pid();
      } else {
        if (ANGLE_MODE) {
          // Outer Angle PID: desired angles (Input_Roll/Pitch) -> target rates (EAR/EAP)
          pid_equation(Input_Roll - KalmanAngleRoll, P_AngleRoll, I_AngleRoll, D_AngleRoll, I_Anglemin, I_Anglemax, &PEAR, &PIAR, &EAR);
          pid_equation(Input_Pitch - KalmanAnglePitch, P_AnglePitch, I_AnglePitch, D_AnglePitch, I_Anglemin, I_Anglemax, &PEAP, &PIAP, &EAP);

          ERR = EAR - RateRoll;
          ERP = EAP - RatePitch;
        } else {
          // Acro (rate) mode: setpoint rates directly from Wi-Fi inputs
          ERR = Input_Roll - RateRoll;
          ERP = Input_Pitch - RatePitch;
        }
        ERY = Input_Yaw - RateYaw;

        pid_equation(ERR, P_RateRoll, I_RateRoll, D_RateRoll, I_Ratemin, I_Ratemax, &PERR, &PIRR, &ORoll);
        pid_equation(ERP, P_RatePitch, I_RatePitch, D_RatePitch, I_Ratemin, I_Ratemax, &PERP, &PIRP, &OPitch);
        pid_equation(ERY, P_RateYaw, I_RateYaw, D_RateYaw, I_Ratemin, I_Ratemax, &PERY, &PIRY, &OYaw);

        if (input_thrust >= 1010.0f) {
          M1 = pulseUsToDuty(input_thrust + OPitch - ORoll - OYaw);
          M2 = pulseUsToDuty(input_thrust - OPitch - ORoll + OYaw);
          M3 = pulseUsToDuty(input_thrust - OPitch + ORoll - OYaw);
          M4 = pulseUsToDuty(input_thrust + OPitch + ORoll + OYaw);
        }
      }
    }

    writeMotors(M1, M2, M3, M4);
  }

  if (currentMillis - lastPrintTime >= 100) {
    lastPrintTime = currentMillis;
    Serial.printf(
        "Ang(R/P): %6.2f %6.2f | Rate(R/P/Y): %6.2f %6.2f %6.2f | PID(R/P/Y): %6.2f %6.2f %6.2f | PWM(12b): %4u %4u %4u %4u | WiFi[%s] Thr:%4.0fus\n",
        KalmanAngleRoll,
        KalmanAnglePitch,
        RateRoll,
        RatePitch,
        RateYaw,
        ORoll,
        OPitch,
        OYaw,
        M1,
        M2,
        M3,
        M4,
        linkConnected ? "ON" : "OFF",
        input_thrust);
  }
}
