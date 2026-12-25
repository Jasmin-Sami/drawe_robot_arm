#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
const uint8_t SERVO_CH = 4;  // rotating_base_joint

const int MIN_US = 500;      // your measured lower limit
const int MAX_US = 2500;     // your measured upper limit0p00000000000000000000298888888888888
const int STEP_US = 5;       // microseconds per step (smaller = smoother)
const int STEP_DELAY_MS = 10; // ms between steps (higher = slower)

int currentUs = 1500;
bool initialized = false;

void moveSlowly(int targetUs) {
  targetUs = constrain(targetUs, MIN_US, MAX_US);

  if (!initialized) {
    // First command jumps directly since starting position is unknown
    currentUs = targetUs;
    pwm.writeMicroseconds(SERVO_CH, currentUs);
    initialized = true;
    return;
  }

  while (currentUs != targetUs) {
    if (targetUs > currentUs) {
      currentUs = min(currentUs + STEP_US, targetUs);
    } else {
      currentUs = max(currentUs - STEP_US, targetUs);
    }
    pwm.writeMicroseconds(SERVO_CH, currentUs);
    delay(STEP_DELAY_MS);
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);
  Serial.println("Enter pulse in microseconds (550-2500, start at 1500):");
}

void loop() {
  if (!Serial.available()) return;
  String input = Serial.readStringUntil('\n');
  input.trim();
  if (input.length() == 0) return;

  int targetUs = constrain(input.toInt(), MIN_US, MAX_US);
  Serial.print("Moving to: ");
  Serial.print(targetUs);
  Serial.println(" us...");

  moveSlowly(targetUs);

  Serial.print("Done at: ");
  Serial.print(currentUs);
  Serial.println(" us");
}