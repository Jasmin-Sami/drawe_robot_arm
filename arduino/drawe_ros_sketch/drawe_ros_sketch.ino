#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Tune these pulse limits to match your servos if needed
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2500;
const int NUM_SERVOS = 5;  // ch 0..4: base, shoulder, forearm, gripper, left_gear

void setServoAngle(uint8_t channel, float angleDeg) {
  angleDeg = constrain(angleDeg, 0.0f, 180.0f);
  float pulseUs = SERVO_MIN_US + (angleDeg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US);
  pwm.writeMicroseconds(channel, (uint16_t)pulseUs);
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);  // Standard 50 Hz for analog/hobby servos
  // No initial setServoAngle() calls here so servos don't jump before ROS sends a pose
  Serial.setTimeout(50);
}

void loop() {
  if (!Serial.available()) return;

  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  float angles[NUM_SERVOS];
  int startIdx = 0;
  for (int i = 0; i < NUM_SERVOS; i++) {
    int commaIdx = line.indexOf(',', startIdx);
    String token = (commaIdx == -1) ? line.substring(startIdx) : line.substring(startIdx, commaIdx);
    angles[i] = token.toFloat();
    if (commaIdx == -1 && i < NUM_SERVOS - 1) return;  // Ignore incomplete lines
    startIdx = commaIdx + 1;
  }

  for (int ch = 0; ch < NUM_SERVOS; ch++) {
    setServoAngle(ch, angles[ch]);
  }
}