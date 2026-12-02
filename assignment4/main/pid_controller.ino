extern float ultraRightFrontCm;
extern float ultraRightBackCm;


// Read by the printing code
float errorDistance = 0;
float errorHeading = 0;
float correction = 0;

// Heading only: makes front == back
void wallFollow1() {
  const float K_PH = 10;  // local

  errorDistance = 0;
  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  correction = K_PH * errorHeading;
}

// Heading + distance
void wallFollow2() {
  const float K_PD = 2.5;  // local
  const float K_PH = 2.5;  // local
  const float DISTANCE_THRESHOLD = 5.0;

  float d_avg = (ultraRightFrontCm + ultraRightBackCm) / 2.0;

  errorDistance = d_avg - DISTANCE_THRESHOLD;
  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  correction = K_PD * errorDistance + K_PH * errorHeading;
}

// Old name still works for main.ino until the state machine is added
void wallFollow() {
  wallFollow2();
}


bool turn90() {
  static unsigned long startMs = 0;
  if (startMs == 0) startMs = millis();

  turnLeftInPlace();

  // ignore the check for the first 400 ms so we leave the old wall first
  if (millis() - startMs < 400) return false;

  if (fabs(ultraRightFrontCm - ultraRightBackCm) < 1.0) {
    stopMotors();
    startMs = 0;   // reset for next turn
    return true;
  }
  return false;
}