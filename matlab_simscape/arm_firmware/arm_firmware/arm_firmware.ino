#include <Servo.h>

const int NUM = 5;
const int PINS[NUM] = {3, 5, 6, 9, 10};      // base, shoulder, forearm, wrist, gripper (PWM pins)

// safe servo range (deg): set to your real mechanical limits
const float MIN_DEG[NUM] = {0,  10,  10,  10,  20};
const float MAX_DEG[NUM] = {180, 170, 170, 170, 160};

// start pose: = [offs(1:4) servoOpen] from robot_calib.m
const float HOME[NUM] = {90, 90, 90, 90, 110};

const float MAX_STEP = 3.0;                  // max deg change per command

Servo servos[NUM];
float current[NUM];

void writeServo(int i, float deg) {
  deg = constrain(deg, MIN_DEG[i], MAX_DEG[i]);
  servos[i].writeMicroseconds(500 + deg * (2000.0 / 180.0));
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < NUM; i++) {
    current[i] = HOME[i];
    servos[i].attach(PINS[i]);
    writeServo(i, HOME[i]);
    delay(300);                              // start servos one at a time
  }
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;

  char buf[80];
  int n = Serial.readBytesUntil('\n', buf, sizeof(buf) - 1);
  buf[n] = 0;

  float v[NUM];
  int count = 0;
  char *tok = strtok(buf, ",");
  while (tok && count < NUM) { v[count++] = atof(tok); tok = strtok(NULL, ","); }
  if (count != NUM) { Serial.println("ERR"); return; }

  for (int i = 0; i < NUM; i++) {
    float target = constrain(v[i], MIN_DEG[i], MAX_DEG[i]);
    float d = target - current[i];
    if (d >  MAX_STEP) d =  MAX_STEP;
    if (d < -MAX_STEP) d = -MAX_STEP;
    current[i] += d;
    writeServo(i, current[i]);
  }
  Serial.println("K");
}