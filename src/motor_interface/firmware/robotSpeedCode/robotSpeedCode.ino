#include <DualVNH5019MotorShield.h>

DualVNH5019MotorShield shield;
const unsigned long commandTimeoutMs = 500;
const int maxShieldSpeed = 400;

char frame[24];
size_t frameLength = 0;
bool discardUntilNewline = false;
bool motorsRunning = false;
unsigned long frameStartedMs = 0;
unsigned long lastCommandMs = 0;

void stopMotors() {
  shield.setM1Speed(0);
  shield.setM2Speed(0);
  motorsRunning = false;
}

bool readSpeed(const char *&cursor, int &speed) {
  bool negative = *cursor == '-';
  if (negative || *cursor == '+') ++cursor;
  if (*cursor < '0' || *cursor > '9') return false;

  int magnitude = 0;
  while (*cursor >= '0' && *cursor <= '9') {
    magnitude = magnitude * 10 + (*cursor++ - '0');
    if (magnitude > maxShieldSpeed) return false;
  }
  speed = negative ? -magnitude : magnitude;
  return true;
}

bool applyCommand(unsigned long now) {
  const char *cursor = frame;
  int left, right;
  if (!readSpeed(cursor, left) || *cursor != ',') return false;
  ++cursor;
  if (!readSpeed(cursor, right)) return false;
  if (*cursor == '\r') ++cursor;
  if (*cursor != '\0') return false;

  shield.setM1Speed(left);
  shield.setM2Speed(-right);  // Same right-motor polarity as the local Uno sketch.
  lastCommandMs = now;
  motorsRunning = left != 0 || right != 0;
  return true;
}

void discardFrame() {
  frameLength = 0;
  discardUntilNewline = true;
  stopMotors();
}

void setup() {
  Serial.begin(115200);
  shield.init();
  stopMotors();
}

void loop() {
  unsigned long now = millis();
  bool commandExpired = motorsRunning && now - lastCommandMs >= commandTimeoutMs;
  bool frameExpired = frameLength > 0 && now - frameStartedMs >= commandTimeoutMs;
  if (commandExpired || frameExpired) {
    if (frameLength > 0) {
      discardFrame();  // A late suffix must not complete an expired command.
    } else {
      stopMotors();
    }
  }

  // Service the watchdog between bytes, including during malformed traffic.
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n') {
    if (!discardUntilNewline) {
      frame[frameLength] = '\0';
      if (!applyCommand(now)) stopMotors();
    }
    frameLength = 0;
    discardUntilNewline = false;
  } else if (!discardUntilNewline) {
    if (c == '\0' || frameLength == sizeof(frame) - 1) {
      discardFrame();
      return;
    }
    if (frameLength == 0) frameStartedMs = now;
    frame[frameLength++] = c;
  }
}
