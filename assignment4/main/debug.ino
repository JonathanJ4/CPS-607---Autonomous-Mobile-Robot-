const uint8_t DBG_ULTRA = 1;
const uint8_t DBG_IR    = 2;
const uint8_t DBG_STATE = 4;

uint8_t debugMask = DBG_ULTRA | DBG_IR | DBG_STATE;
static unsigned long lastDebugMs = 0;

// Serial Monitor: u = toggle ultrasonic, i = toggle IR, s = toggle state/pose
void debugPrint(unsigned long now) {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'u') debugMask ^= DBG_ULTRA;
    if (c == 'i') debugMask ^= DBG_IR;
    if (c == 's') debugMask ^= DBG_STATE;
  }

  if (now - lastDebugMs < 200) return;
  lastDebugMs = now;

  if (debugMask & DBG_ULTRA) { printUltraFront(); printUltraRightFront(); printUltraRightBack(); }
  if (debugMask & DBG_IR)    { printIrFront(); printIrBack(); }
  if (debugMask & DBG_STATE) {
    Serial.print(F("STATE: ")); Serial.print(state);
    Serial.print(F("  LEG: "));  Serial.print(leg);
    Serial.print(F("  POSE: ")); Serial.print(pose.x); Serial.print(", ");
    Serial.print(pose.y); Serial.print(", "); Serial.print(pose.theta);
    Serial.print(F("  V: ")); Serial.println(vFwdCmps);
  }
}