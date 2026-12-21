#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <math.h>
#include <string.h>
#include "esp32-hal-ledc.h"
#include "blackbox.h"

// Wi-Fi AP settings
const char *ssid = "ESP-DRONE_F09E9E21DB55";
const char *password = "12345678";
const IPAddress apIP(192, 168, 43, 42);

// UDP settings (Core 0)
const int udpPort = 2390;
WiFiUDP udp;
byte udpBuffer[31];
unsigned long lastPacketTime = 0;
const unsigned long disconnectionTimeout = 500;

// Shared control data (written by Core 0, read by Core 1)
portMUX_TYPE inputMux = portMUX_INITIALIZER_UNLOCKED;
float sharedRoll = 0, sharedPitch = 0, sharedYaw = 0;
uint16_t sharedThrust = 0;
bool sharedConnected = false;

// Shared Angle PID gains (written by Core 0 WebServer, read by Core 1 loop)
portMUX_TYPE pidMux = portMUX_INITIALIZER_UNLOCKED;
WebServer server(80);

// I2C pins
const uint8_t I2C_SDA_PIN = 21;
const uint8_t I2C_SCL_PIN = 22;
const bool SerialDebug = false; // Set to true to enable serial debug output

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

// Toggle startup motor spin confirmation (FL -> BL -> BR -> FR)
const bool ENABLE_STARTUP_MOTOR_TEST = false;
const float STARTUP_TEST_PULSE_US = 1120.0f;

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
BlackboxLogger blackbox;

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

// BME280 Barometer & 2D Altitude Kalman variables (cm, cm/s, cm/s^2)
uint8_t bme280Address = 0x76;
bool bme280Ready = false;
uint16_t dig_T1 = 0, dig_P1 = 0;
int16_t dig_T2 = 0, dig_T3 = 0, dig_P2 = 0, dig_P3 = 0, dig_P4 = 0, dig_P5 = 0;
int16_t dig_P6 = 0, dig_P7 = 0, dig_P8 = 0, dig_P9 = 0;
float AltitudeBarometer = 0.0f;
float AltitudeBarometerStartUp = 0.0f;
float AccZInertial = 0.0f;
float AltitudeKalman = 0.0f;         // Estimated relative altitude [cm]
float VerticalVelocityKalman = 0.0f; // Estimated vertical velocity [cm/s]
float P_alt[2][2] = {{0.0f, 0.0f}, {0.0f, 0.0f}};

// Outer PID (Angle mode) — ArduPilot ATC_ANG_*_P baseline (range 3.0..12.0, default 4.5)
float P_AngleRoll = 3.50, P_AnglePitch = 3.50;
float I_AngleRoll = 0.00, I_AnglePitch = 0.00;
float D_AngleRoll = 0.00, D_AnglePitch = 0.00;
float sharedP_AngleRoll = 3.50, sharedP_AnglePitch = 3.50;
float sharedI_AngleRoll = 0.00, sharedI_AnglePitch = 0.00;
float sharedD_AngleRoll = 0.00, sharedD_AnglePitch = 0.00;
float I_Anglemax = 400.0, I_Anglemin = -400.0;
float PEAR = 0, PEAP = 0;
float PIAR = 0, PIAP = 0;
float PDAR = 0, PDAP = 0;
float EAR = 0, EAP = 0;

// Inner PID (Rate) — converted from ArduPilot 10-inch F450 baseline (rad/s -> deg/s, normalized -> us)
float P_RateRoll = 0.85, P_RatePitch = 0.85, P_RateYaw = 1.75;
float I_RateRoll = 0.90, I_RatePitch = 0.90, I_RateYaw = 0.35;
float D_RateRoll = 0.025, D_RatePitch = 0.025, D_RateYaw = 0.00;
float I_Ratemax = 150.0, I_Ratemin = -150.0;
float V_max = 400.0, V_min = -400.0;
float PERR = 0, PERP = 0, PERY = 0;
float PIRR = 0, PIRP = 0, PIRY = 0;
float PDRR = 0, PDRP = 0, PDRY = 0;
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

void startupMotorTest() {
  const uint16_t testDuty = pulseUsToDuty(STARTUP_TEST_PULSE_US);
  const char *names[4] = {"FL (M1)", "BL (M2)", "BR (M3)", "FR (M4)"};
  Serial.println("Startup motor check: FL -> BL -> BR -> FR");
  for (uint8_t i = 0; i < 4; i++) {
    Serial.printf("  Spinning %s...\n", names[i]);
    writeMotors(
        i == 0 ? testDuty : ESC_MIN_DUTY,
        i == 1 ? testDuty : ESC_MIN_DUTY,
        i == 2 ? testDuty : ESC_MIN_DUTY,
        i == 3 ? testDuty : ESC_MIN_DUTY);
    delay(300);
    writeMotors(ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY, ESC_MIN_DUTY);
    delay(200);
  }
}

void ledStartupDoubleBlink() {
  for (int i = 0; i < 2; i++) {
    digitalWrite(2, HIGH);
    delay(80);
    digitalWrite(2, LOW);
    delay(120);
  }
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

void barometer_signals() {
  Wire.beginTransmission(bme280Address);
  Wire.write(0xF7);
  Wire.endTransmission();
  Wire.requestFrom(bme280Address, (uint8_t)6);
  if (Wire.available() < 6) {
    return;
  }

  uint32_t press_msb = Wire.read();
  uint32_t press_lsb = Wire.read();
  uint32_t press_xlsb = Wire.read();
  uint32_t temp_msb = Wire.read();
  uint32_t temp_lsb = Wire.read();
  uint32_t temp_xlsb = Wire.read();

  uint32_t adc_P = (press_msb << 12) | (press_lsb << 4) | (press_xlsb >> 4);
  uint32_t adc_T = (temp_msb << 12) | (temp_lsb << 4) | (temp_xlsb >> 4);

  int32_t var1 = ((((int32_t)(adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
  int32_t var2 = (((((int32_t)(adc_T >> 4) - ((int32_t)dig_T1)) * ((int32_t)(adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
  int32_t t_fine = var1 + var2;

  var1 = (t_fine >> 1) - (int32_t)64000;
  var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)dig_P6);
  var2 = var2 + ((var1 * ((int32_t)dig_P5)) << 1);
  var2 = (var2 >> 2) + (((int32_t)dig_P4) << 16);
  var1 = (((dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) + ((((int32_t)dig_P2) * var1) >> 1)) >> 18;
  var1 = ((((32768 + var1)) * ((int32_t)dig_P1)) >> 15);
  if (var1 == 0) {
    return;
  }

  uint32_t p = (((uint32_t)(((int32_t)1048576) - (int32_t)adc_P) - (var2 >> 12))) * 3125;
  if (p < 0x80000000UL) {
    p = (p << 1) / ((uint32_t)var1);
  } else {
    p = (p / (uint32_t)var1) * 2;
  }
  var1 = (((int32_t)dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
  var2 = (((int32_t)(p >> 2)) * ((int32_t)dig_P8)) >> 13;
  p = (uint32_t)((int32_t)p + ((var1 + var2 + dig_P7) >> 4));

  double pressureHpa = (double)p / 100.0;
  AltitudeBarometer = (float)(44330.0 * (1.0 - pow(pressureHpa / 1013.25, 1.0 / 5.255)) * 100.0);
}

void initialiseBaro() {
  Wire.beginTransmission(0x76);
  if (Wire.endTransmission() == 0) {
    bme280Address = 0x76;
    bme280Ready = true;
  } else {
    Wire.beginTransmission(0x77);
    if (Wire.endTransmission() == 0) {
      bme280Address = 0x77;
      bme280Ready = true;
    } else {
      bme280Ready = false;
      Serial.println("BME280 not found on 0x76/0x77!");
      return;
    }
  }

  // Normal mode, Temp x2, Pressure x16; standby 0.5 ms, IIR filter x16
  Wire.beginTransmission(bme280Address);
  Wire.write(0xF4);
  Wire.write(0x57);
  Wire.endTransmission();
  Wire.beginTransmission(bme280Address);
  Wire.write(0xF5);
  Wire.write(0x14);
  Wire.endTransmission();

  uint8_t data[24] = {0};
  Wire.beginTransmission(bme280Address);
  Wire.write(0x88);
  Wire.endTransmission();
  Wire.requestFrom(bme280Address, (uint8_t)24);
  for (uint8_t i = 0; i < 24 && Wire.available(); i++) {
    data[i] = Wire.read();
  }

  dig_T1 = (uint16_t)((data[1] << 8) | data[0]);
  dig_T2 = (int16_t)((data[3] << 8) | data[2]);
  dig_T3 = (int16_t)((data[5] << 8) | data[4]);
  dig_P1 = (uint16_t)((data[7] << 8) | data[6]);
  dig_P2 = (int16_t)((data[9] << 8) | data[8]);
  dig_P3 = (int16_t)((data[11] << 8) | data[10]);
  dig_P4 = (int16_t)((data[13] << 8) | data[12]);
  dig_P5 = (int16_t)((data[15] << 8) | data[14]);
  dig_P6 = (int16_t)((data[17] << 8) | data[16]);
  dig_P7 = (int16_t)((data[19] << 8) | data[18]);
  dig_P8 = (int16_t)((data[21] << 8) | data[20]);
  dig_P9 = (int16_t)((data[23] << 8) | data[22]);

  // Let IIR filter settle before averaging ground reference altitude
  for (int i = 0; i < 30; i++) {
    barometer_signals();
    delay(2);
  }
  AltitudeBarometerStartUp = 0.0f;
  const int baroSamples = 250;
  for (int i = 0; i < baroSamples; i++) {
    barometer_signals();
    AltitudeBarometerStartUp += AltitudeBarometer;
    delay(2);
  }
  AltitudeBarometerStartUp /= baroSamples;
  Serial.printf("BME280 ready at 0x%02X | Baseline: %.2f m\n", bme280Address, AltitudeBarometerStartUp / 100.0f);
}

void kalman_2d(float accZInertialCmS2, float baroAltitudeCm) {
  // Predict state: [altitude, vertical_velocity]
  AltitudeKalman = AltitudeKalman + VerticalVelocityKalman * DT + 0.5f * DT * DT * accZInertialCmS2;
  VerticalVelocityKalman = VerticalVelocityKalman + DT * accZInertialCmS2;

  // Predict covariance P = F * P * F^T + Q (sigma_acc = 10 cm/s^2)
  const float dt2 = DT * DT;
  const float dt3 = dt2 * DT;
  const float dt4 = dt2 * dt2;
  const float accVar = 10.0f * 10.0f;

  float p00 = P_alt[0][0] + DT * (P_alt[1][0] + P_alt[0][1]) + dt2 * P_alt[1][1] + 0.25f * dt4 * accVar;
  float p01 = P_alt[0][1] + DT * P_alt[1][1] + 0.5f * dt3 * accVar;
  float p10 = P_alt[1][0] + DT * P_alt[1][1] + 0.5f * dt3 * accVar;
  float p11 = P_alt[1][1] + dt2 * accVar;

  // Measurement update with barometer altitude (sigma_baro = 30 cm)
  const float rBaro = 30.0f * 30.0f;
  float sInnov = p00 + rBaro;
  float k0 = p00 / sInnov;
  float k1 = p10 / sInnov;

  float innovation = baroAltitudeCm - AltitudeKalman;
  AltitudeKalman = AltitudeKalman + k0 * innovation;
  VerticalVelocityKalman = VerticalVelocityKalman + k1 * innovation;

  P_alt[0][0] = (1.0f - k0) * p00;
  P_alt[0][1] = (1.0f - k0) * p01;
  P_alt[1][0] = p10 - k1 * p00;
  P_alt[1][1] = p11 - k1 * p01;
}

void pid_equation(float Error, float P, float I, float D, float I_min, float I_max, float *PrevError, float *PrevItem, float *PrevDterm, float *Output) {
  float Pterm = P * Error;
  *PrevItem += I * (Error + *PrevError) * DT / 2;
  *PrevItem = constrain(*PrevItem, I_min, I_max);
  float rawDterm = D * (Error - *PrevError) / DT;
  // ArduPilot 20 Hz D-term low-pass filter for 10-inch props (ATC_RAT_*_FLTD = 20 Hz)
  const float dFilterAlpha = 0.3345f; // (2*pi*20*0.004) / (1 + 2*pi*20*0.004)
  *PrevDterm = *PrevDterm + dFilterAlpha * (rawDterm - *PrevDterm);
  *Output = Pterm + *PrevItem + *PrevDterm;
  *Output = constrain(*Output, V_min, V_max);
  *PrevError = Error;
}

void reset_pid() {
  PERR = PERP = PERY = PIRR = PIRP = PIRY = PDRR = PDRP = PDRY = 0;
  PEAR = PEAP = PIAR = PIAP = PDAR = PDAP = 0;
}

const char tuner_html[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Drone Angle PID &amp; Logger</title>
<style>
body{font-family:sans-serif;max-width:420px;margin:16px auto;padding:0 12px}
table{width:100%;border-collapse:collapse;margin-bottom:10px}
td,th{padding:4px;text-align:left}
input{width:80px;padding:4px}
button,a.btn{padding:8px 12px;margin:4px 4px 4px 0;display:inline-block;text-decoration:none;border:1px solid #444;background:#eee;color:#000;cursor:pointer}
</style>
</head>
<body>
<h3>Angle PID Tuner</h3>
<form onsubmit="savePid(event)">
<table>
<tr><th>Axis</th><th>P</th><th>I</th><th>D</th></tr>
<tr><td>Roll</td><td><input id="pr" type="number" step="0.001" min="0"></td><td><input id="ir" type="number" step="0.001" min="0"></td><td><input id="dr" type="number" step="0.001" min="0"></td></tr>
<tr><td>Pitch</td><td><input id="pp" type="number" step="0.001" min="0"></td><td><input id="ip" type="number" step="0.001" min="0"></td><td><input id="dp" type="number" step="0.001" min="0"></td></tr>
</table>
<button type="submit">Update Angle PID</button>
<button type="button" onclick="syncPitch()">Copy Roll to Pitch</button>
</form>
<div id="pidMsg"></div>
<hr>
<h3>Blackbox Logging</h3>
<button type="button" onclick="setLog('start')">Start Log</button>
<button type="button" onclick="setLog('stop')">Stop Log</button>
<button type="button" onclick="loadStatus()">Refresh</button>
<a class="btn" href="/csv" download="blackbox.csv">Download CSV</a>
<div id="logMsg"></div>
<script>
function loadStatus(){
  fetch('/status').then(r=>r.json()).then(d=>{
    pr.value=d.pr; ir.value=d.ir; dr.value=d.dr;
    pp.value=d.pp; ip.value=d.ip; dp.value=d.dp;
    logMsg.textContent='Recording: '+(d.rec?'ON':'OFF')+' | RAM: '+d.ram+' | Flash: '+d.flash+' frames';
  });
}
function syncPitch(){ pp.value=pr.value; ip.value=ir.value; dp.value=dr.value; }
function savePid(e){
  e.preventDefault();
  var q='pr='+pr.value+'&ir='+ir.value+'&dr='+dr.value+'&pp='+pp.value+'&ip='+ip.value+'&dp='+dp.value;
  fetch('/set?'+q).then(r=>r.text()).then(t=>{ pidMsg.textContent=t; });
}
function setLog(c){
  fetch('/log?cmd='+c).then(()=>{ setTimeout(loadStatus, 120); });
}
loadStatus();
</script>
</body>
</html>
)rawliteral";

void getAnglePidGains(float &pr, float &ir, float &dr, float &pp, float &ip, float &dp) {
  portENTER_CRITICAL(&pidMux);
  pr = sharedP_AngleRoll;
  ir = sharedI_AngleRoll;
  dr = sharedD_AngleRoll;
  pp = sharedP_AnglePitch;
  ip = sharedI_AnglePitch;
  dp = sharedD_AnglePitch;
  portEXIT_CRITICAL(&pidMux);
}

void sendStatusJson() {
  float pr, ir, dr, pp, ip, dp;
  getAnglePidGains(pr, ir, dr, pp, ip, dp);

  char json[192];
  snprintf(json, sizeof(json),
           "{\"pr\":%.3f,\"ir\":%.3f,\"dr\":%.3f,\"pp\":%.3f,\"ip\":%.3f,\"dp\":%.3f,"
           "\"rec\":%s,\"ram\":%u,\"flash\":%u}",
           pr, ir, dr, pp, ip, dp,
           blackbox.isRecording() ? "true" : "false",
           static_cast<unsigned>(blackbox.getRamFrames()),
           static_cast<unsigned>(blackbox.getFlashFrames()));
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send(200, "application/json", json);
}

void webCsvChunkWriter(const char* chunk, void* /*ctx*/) {
  server.sendContent(chunk);
}

void setupWebServer() {
  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
    server.send_P(200, "text/html", tuner_html);
  });

  server.on("/status", HTTP_GET, sendStatusJson);

  server.on("/set", HTTP_GET, []() {
    portENTER_CRITICAL(&pidMux);
    if (server.hasArg("pr")) sharedP_AngleRoll = max(0.0f, server.arg("pr").toFloat());
    if (server.hasArg("ir")) sharedI_AngleRoll = max(0.0f, server.arg("ir").toFloat());
    if (server.hasArg("dr")) sharedD_AngleRoll = max(0.0f, server.arg("dr").toFloat());
    if (server.hasArg("pp")) sharedP_AnglePitch = max(0.0f, server.arg("pp").toFloat());
    if (server.hasArg("ip")) sharedI_AnglePitch = max(0.0f, server.arg("ip").toFloat());
    if (server.hasArg("dp")) sharedD_AnglePitch = max(0.0f, server.arg("dp").toFloat());
    portEXIT_CRITICAL(&pidMux);
    server.send(200, "text/plain", "Angle PID Updated");
  });

  server.on("/log", HTTP_GET, []() {
    if (server.hasArg("cmd")) {
      String cmd = server.arg("cmd");
      if (cmd == "start") {
        blackbox.setManualRecording(true);
      } else if (cmd == "stop") {
        blackbox.setManualRecording(false);
      }
    }
    sendStatusJson();
  });

  server.on("/csv", HTTP_GET, []() {
    if (blackbox.isRecording() || blackbox.getRamFrames() > 0) {
      server.send(409, "text/plain", "Stop logging and disarm before downloading CSV");
      return;
    }
    if (blackbox.getFlashFrames() == 0) {
      server.send(404, "text/plain", "No saved blackbox log");
      return;
    }
    server.sendHeader("Content-Disposition", "attachment; filename=\"blackbox.csv\"");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/csv", "");
    blackbox.streamCsv(webCsvChunkWriter, nullptr);
    server.sendContent("");
  });

  server.begin();
  Serial.println("Web PID Tuner ready at http://192.168.43.42/");
}

// Core 0 task: handles wireless UDP control link and non-blocking WebServer
void wifiControlTask(void *parameter) {
  for (;;) {
    processUdpData();
    server.handleClient();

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

  Serial.println("Calibrating IMU...");
  initialiseIMU(2000);
  Serial.println("Calibrating BME280...");
  initialiseBaro();
  blackbox.begin();

  if (!ENABLE_ESC_CALIBRATION && ENABLE_STARTUP_MOTOR_TEST) {
    startupMotorTest();
  }
  ledStartupDoubleBlink();
  setupWebServer();

  // Pin wireless control link + non-blocking WebServer to Core 0; Arduino loop() runs on Core 1
  xTaskCreatePinnedToCore(
      wifiControlTask,
      "WiFiControlTask",
      6144,
      NULL,
      1,
      NULL,
      0);

  Serial.printf("Wi-Fi link on Core 0 | IMU + BME280 + %s PID + 250Hz 12-bit ESC PWM on Core %d\n",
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

    getAnglePidGains(P_AngleRoll, I_AngleRoll, D_AngleRoll, P_AnglePitch, I_AnglePitch, D_AnglePitch);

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

    if (bme280Ready) {
      barometer_signals();
      AltitudeBarometer -= AltitudeBarometerStartUp;

      float rollRad = KalmanAngleRoll * (3.14159265f / 180.0f);
      float pitchRad = KalmanAnglePitch * (3.14159265f / 180.0f);
      float accZWorldG = -sin(pitchRad) * AccX +
                         cos(pitchRad) * sin(rollRad) * AccY +
                         cos(pitchRad) * cos(rollRad) * AccZ;
      AccZInertial = (accZWorldG - 1.0f) * 981.0f;
      kalman_2d(AccZInertial, AltitudeBarometer);
    }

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
          pid_equation(Input_Roll - KalmanAngleRoll, P_AngleRoll, I_AngleRoll, D_AngleRoll, I_Anglemin, I_Anglemax, &PEAR, &PIAR, &PDAR, &EAR);
          pid_equation(Input_Pitch - KalmanAnglePitch, P_AnglePitch, I_AnglePitch, D_AnglePitch, I_Anglemin, I_Anglemax, &PEAP, &PIAP, &PDAP, &EAP);

          ERR = EAR - RateRoll;
          ERP = EAP - RatePitch;
        } else {
          // Acro (rate) mode: setpoint rates directly from Wi-Fi inputs
          ERR = Input_Roll - RateRoll;
          ERP = Input_Pitch - RatePitch;
        }
        ERY = Input_Yaw - RateYaw;

        pid_equation(ERR, P_RateRoll, I_RateRoll, D_RateRoll, I_Ratemin, I_Ratemax, &PERR, &PIRR, &PDRR, &ORoll);
        pid_equation(ERP, P_RatePitch, I_RatePitch, D_RatePitch, I_Ratemin, I_Ratemax, &PERP, &PIRP, &PDRP, &OPitch);
        pid_equation(ERY, P_RateYaw, I_RateYaw, D_RateYaw, I_Ratemin, I_Ratemax, &PERY, &PIRY, &PDRY, &OYaw);

        if (input_thrust >= 1010.0f) {
          M1 = pulseUsToDuty(input_thrust - OPitch + ORoll - OYaw);
          M2 = pulseUsToDuty(input_thrust + OPitch + ORoll + OYaw);
          M3 = pulseUsToDuty(input_thrust + OPitch - ORoll - OYaw);
          M4 = pulseUsToDuty(input_thrust - OPitch - ORoll + OYaw);
        }
      }
    }

    writeMotors(M1, M2, M3, M4);

    const bool armed = linkConnected && (input_thrust >= 1010.0f);
    blackbox.update(armed,
                    KalmanAngleRoll,
                    KalmanAnglePitch,
                    RateRoll,
                    RatePitch,
                    RateYaw,
                    Input_Roll,
                    Input_Pitch,
                    Input_Yaw,
                    ORoll,
                    OPitch,
                    OYaw,
                    AltitudeKalman,
                    VerticalVelocityKalman,
                    input_thrust,
                    M1,
                    M2,
                    M3,
                    M4,
                    linkConnected,
                    ANGLE_MODE,
                    bme280Ready);
  }

  blackbox.handleSerial(linkConnected && (input_thrust >= 1010.0f));

  if ((currentMillis - lastPrintTime >= 100)&& SerialDebug) {
    lastPrintTime = currentMillis;
    Serial.printf(
        "Alt: %5.2fm Vel: %5.2fm/s | Ang(R/P): %6.2f %6.2f | Rate(R/P/Y): %6.2f %6.2f %6.2f | PID(R/P/Y): %6.2f %6.2f %6.2f | PWM(12b): %4u %4u %4u %4u | WiFi[%s] Thr:%4.0fus\n",
        AltitudeKalman / 100.0f,
        VerticalVelocityKalman / 100.0f,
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
