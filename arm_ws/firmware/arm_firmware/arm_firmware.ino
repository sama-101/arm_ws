// Receives frames like <90,90,90,90,10> and drives five servos.
// Order: joint1, joint2, joint3, joint4, gripper (angles in degrees).

#if defined(ESP32)
  #include <ESP32Servo.h>
  const int PINS[] = {13, 14, 27, 26, 25};
#else
  #include <Servo.h>
  const int PINS[] = {9, 10, 11, 6, 5};
#endif

const int COUNT = 5;
const int HOME_ANGLE[COUNT] = {90, 90, 90, 90, 10};

Servo servos[COUNT];
char buffer[40];
unsigned int used = 0;
bool receiving = false;

void applyFrame() {
  int a[COUNT];
  if (sscanf(buffer, "%d,%d,%d,%d,%d", &a[0], &a[1], &a[2], &a[3], &a[4]) != COUNT) {
    return;  // ignore damaged frames
  }
  for (int i = 0; i < COUNT; i++) {
    servos[i].write(constrain(a[i], 0, 180));
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < COUNT; i++) {
    servos[i].attach(PINS[i]);
    servos[i].write(HOME_ANGLE[i]);
  }
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '<') {
      receiving = true;
      used = 0;
    } else if (c == '>' && receiving) {
      buffer[used] = '\0';
      receiving = false;
      applyFrame();
    } else if (receiving) {
      if (used < sizeof(buffer) - 1) {
        buffer[used++] = c;
      } else {
        receiving = false;  // too long, drop it
      }
    }
  }
}
