#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>

// Wi-Fi AP settings
const char *ssid = "ESP-DRONE_F09E9E21DB55";
const char *password = "12345678";
const IPAddress apIP(192, 168, 43, 42);

// UDP settings
const int udpPort = 2390;
WiFiUDP udp;
byte udpBuffer[31];

// Control variables
float Input_Pitch = 0, Input_Roll = 0, Input_Yaw = 0;
uint16_t thrust = 0;
unsigned long lastPacketTime = 0;
const unsigned long disconnectionTimeout = 800;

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

// decoder function
void notifySetpointsStopDecoder(const void *data, size_t datalen) {
  Serial.println("Stop command received");
  Input_Roll = 0;
  Input_Pitch = 0;
  Input_Yaw = 0;
  thrust = 0;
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

      Input_Roll = setpoint.roll;
      Input_Pitch = setpoint.pitch;
      Input_Yaw = setpoint.yaw;
      thrust = setpoint.thrust;

      lastPacketTime = millis();

      // Scale thrust to 0-100 range
      float thrustPercentage = (float)thrust / 65535.0 * 100.0;

      Serial.print("Roll: "); Serial.print(Input_Roll);
      Serial.print(", Pitch: "); Serial.print(Input_Pitch);
      Serial.print(", Yaw: "); Serial.print(Input_Yaw);
      Serial.print(", Thrust: "); Serial.print(thrust);
      Serial.print(" ("); Serial.print(thrustPercentage, 1); Serial.println("%)");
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

void setup() {
  Serial.begin(115200);
  setupWiFi();
  pinMode(2, OUTPUT);
  digitalWrite(2, LOW);
  Serial.println("Wi-Fi link ready");
}

void loop() {
  unsigned long currentMillis = millis();

  processUdpData();

  if (currentMillis - lastPacketTime > disconnectionTimeout) {
    Input_Roll = Input_Pitch = Input_Yaw = 0;
    thrust = 0;
    digitalWrite(2, LOW);
  } else {
    digitalWrite(2, HIGH);
  }
}
