#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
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

  Serial.printf("Wi-Fi link running on Core 0 | Flight loop running on Core %d\n", xPortGetCoreID());
}

// Core 1 loop: reads latest control inputs and will run IMU, sensor fusion, PID, and flight logic
void loop() {
  getControlInputs(Input_Roll, Input_Pitch, Input_Yaw, thrust, linkConnected);

  unsigned long currentMillis = millis();
  if (linkConnected && (currentMillis - lastPrintTime >= 100)) {
    lastPrintTime = currentMillis;
    float thrustPercentage = (float)thrust / 65535.0f * 100.0f;

    Serial.print("Core "); Serial.print(xPortGetCoreID());
    Serial.print(" | Roll: "); Serial.print(Input_Roll);
    Serial.print(", Pitch: "); Serial.print(Input_Pitch);
    Serial.print(", Yaw: "); Serial.print(Input_Yaw);
    Serial.print(", Thrust: "); Serial.print(thrust);
    Serial.print(" ("); Serial.print(thrustPercentage, 1); Serial.println("%)");
  }

  vTaskDelay(pdMS_TO_TICKS(1));
}
