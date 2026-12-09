// Wi-Fi version for ESP32. The board creates its own network and
// receives frames like <90,90,90,90,10> over UDP.
// Order: joint1, joint2, joint3, joint4, gripper (angles in degrees).

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>

const char *WIFI_NAME = "RobotArm";
const char *WIFI_PASSWORD = "12345678";
const unsigned int UDP_PORT = 8888;

const int COUNT = 5;
const int PINS[COUNT] = {13, 14, 27, 26, 25};
const int HOME_ANGLE[COUNT] = {90, 90, 90, 90, 10};

Servo servos[COUNT];
WiFiUDP udp;
char packet[40];

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < COUNT; i++) {
    servos[i].attach(PINS[i]);
    servos[i].write(HOME_ANGLE[i]);
  }
  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_NAME, WIFI_PASSWORD);
  udp.begin(UDP_PORT);
  Serial.print("Wi-Fi ready, IP: ");
  Serial.println(WiFi.softAPIP());
}

void loop() {
  if (udp.parsePacket() <= 0) {
    return;
  }
  int length = udp.read(packet, sizeof(packet) - 1);
  if (length <= 0) {
    return;
  }
  packet[length] = '\0';

  int a[COUNT];
  if (sscanf(packet, "<%d,%d,%d,%d,%d>", &a[0], &a[1], &a[2], &a[3], &a[4]) != COUNT) {
    return;  // ignore damaged packets
  }
  for (int i = 0; i < COUNT; i++) {
    servos[i].write(constrain(a[i], 0, 180));
  }
}
