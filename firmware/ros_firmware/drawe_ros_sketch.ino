#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Pulse limits of the servos
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
const int NUM_SERVOS = 5;  // ch 0..4: base, shoulder, forearm, gripper, left_gear

// ---- Smoothing settings ----
// The servos are updated every UPDATE_MS (50 Hz).
const unsigned long UPDATE_MS = 20;

// 1.0 = track ROS 50 Hz interpolated waypoints directly (crisp corners, no lag).
// Drop to 0.85f if you want slight extra damping.
const float SMOOTHING = 1.0f;

// Safety limit: the servo never moves faster than this.
const float MAX_SPEED_DEG_S = 120.0f;

float targetDeg[NUM_SERVOS];
float currentDeg[NUM_SERVOS];
float writtenDeg[NUM_SERVOS];
bool haveTarget = false;
unsigned long lastUpdate = 0;

char lineBuf[96];
uint8_t lineLen = 0;
bool lineOverflow = false;

void setServoAngle(uint8_t channel, float angleDeg) {
  angleDeg = constrain(angleDeg, 0.0f, 180.0f);
  float pulseUs = SERVO_MIN_US + (angleDeg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  pwm.writeMicroseconds(channel, (uint16_t)(pulseUs + 0.5f));
}

// Parse "a0,a1,a2,a3,a4" and store it as the new target.
void handleLine(char* line) {
  float angles[NUM_SERVOS];
  char* p = line;
  for (int i = 0; i < NUM_SERVOS; i++) {
    char* end;
    angles[i] = (float)strtod(p, &end);
    if (end == p) return;                 // not a number: ignore the line
    p = end;
    if (i < NUM_SERVOS - 1) {
      if (*p != ',') return;              // incomplete line: ignore it
      p++;
    }
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    targetDeg[i] = constrain(angles[i], 0.0f, 180.0f);
    if (!haveTarget) {
      // First command: go straight to the target, then rate-limit afterwards.
      currentDeg[i] = targetDeg[i];
      writtenDeg[i] = targetDeg[i];
      setServoAngle(i, targetDeg[i]);
    }
  }
  haveTarget = true;
}

// Read serial without blocking (no String, no timeouts).
void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n') {
      if (!lineOverflow && lineLen > 0) {
        lineBuf[lineLen] = 0;
        handleLine(lineBuf);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (c != '\r') {
      if (lineLen < sizeof(lineBuf) - 1) {
        lineBuf[lineLen++] = c;
      } else {
        lineOverflow = true;              // discard rest of line until '\n'
      }
    }
  }
}

// Move every servo toward its target, capped by MAX_SPEED_DEG_S.
void updateServos() {
  if (!haveTarget) return;
  const float maxStep = MAX_SPEED_DEG_S * (UPDATE_MS / 1000.0f);

  for (int ch = 0; ch < NUM_SERVOS; ch++) {
    float diff = targetDeg[ch] - currentDeg[ch];
    float step = diff * SMOOTHING;
    if (step > maxStep) step = maxStep;
    if (step < -maxStep) step = -maxStep;
    if (fabs(diff) < 0.02f) {
      currentDeg[ch] = targetDeg[ch];
    } else {
      currentDeg[ch] += step;
    }

    // Do not rewrite the servo for changes smaller than 0.01 degree
    if (fabs(currentDeg[ch] - writtenDeg[ch]) >= 0.01f) {
      setServoAngle(ch, currentDeg[ch]);
      writtenDeg[ch] = currentDeg[ch];
    }
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);       // Standard 50 Hz for analog/hobby servos
  Wire.setClock(400000);    // faster I2C: less time spent writing servos
}

void loop() {
  readSerial();

  unsigned long now = millis();
  if (now - lastUpdate >= UPDATE_MS) {
    lastUpdate = now;
    updateServos();
  }
}