#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const bool DEBUG_ECHO = true;   // false for real drawing runs

Adafruit_PWMServoDriver pca(0x40);
const int NUM = 5;              // base, shoulder, forearm, wrist, gripper
const float MIN_DEG[NUM] = {0, 10, 10, 0, 20};
const float MAX_DEG[NUM] = {180, 170, 170, 170, 160};
const float HOME[NUM]    = {90, 70, 90, 0, 110};   // matches robot_calib.m
const float MAX_STEP = 3.0;
float current[NUM];

void writeServo(int i, float deg) {
  pca.writeMicroseconds(i, (uint16_t)(500 + deg * 2000.0 / 180.0));
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  Wire.beginTransmission(0x40);
  if (Wire.endTransmission() != 0) Serial.println("D:PCA9685 NOT FOUND");
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  for (int i = 0; i < NUM; i++) {
    current[i] = HOME[i];
    writeServo(i, current[i]);
    delay(300);
  }
  Serial.println("READY");
}

void loop() {
  if (!Serial.available()) return;

  char buf[80];
  int n = Serial.readBytesUntil('\n', buf, sizeof(buf) - 1);
  buf[n] = 0;
  if (DEBUG_ECHO) { Serial.print("D:got "); Serial.println(buf); }

  float v[NUM];
  int count = 0;
  char *tok = strtok(buf, ",");
  while (tok && count < NUM) { v[count++] = atof(tok); tok = strtok(NULL, ","); }
  if (count != NUM) { Serial.println("ERR"); return; }

  for (int i = 0; i < NUM; i++) {
    float target = constrain(v[i], MIN_DEG[i], MAX_DEG[i]);
    current[i] += constrain(target - current[i], -MAX_STEP, MAX_STEP);
    writeServo(i, current[i]);
    }

  if (DEBUG_ECHO) {
    Serial.print("D:out");
    for (int i = 0; i < NUM; i++) {
      Serial.print(i == 0 ? " " : ",");
      Serial.print(current[i], 1);                            // degrees
      Serial.print('(');
      Serial.print((uint16_t)(500 + current[i] * 2000.0 / 180.0));  // microseconds
      Serial.print("us)");
    }
    Serial.println();
  }

  Serial.println("K");
}