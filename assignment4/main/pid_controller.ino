extern float ultraRightFrontCm;
extern float ultraRightBackCm;

void turnLeftInPlace();
void stopMotors();

const float DISTANCE_THRESHOLD = 20.0;   // wallFollow2 target distance (cm)

// Read by the printing code
float errorDistance = 0;
float errorHeading  = 0;
float correction    = 0;

// =====================================
// WALL FOLLOW 1: heading + hold starting distance (I on distance)
// =====================================
static float         wf1Target     = 0;      // distance to hold (cm)
static bool          wf1HaveTarget = false;
static float         wf1Integral   = 0;      // cm * s
static unsigned long lastWf1Ms     = 0;

// Call to re-capture the target (e.g. if you re-enter this state)
void resetWallFollow1() {
  wf1HaveTarget = false;
  wf1Integral   = 0;
}

void wallFollow1() {
  const float K_PH  = 10;    // local
  const float K_PD  = 2.5;    // local
  const float K_I   = 1;    // local, start small
  const float I_MAX = 40.0;   // clamp on integral (cm*s)

  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  // bad reading: heading only, don't touch the distance logic
  if (ultraRightFrontCm < 0 || ultraRightBackCm < 0) {
    errorDistance = 0;
    correction = K_PH * errorHeading;
    return;
  }

  float d_avg = (ultraRightFrontCm + ultraRightBackCm) / 2.0;
  unsigned long now = millis();

  // first valid reading: remember this distance as the target
  if (!wf1HaveTarget) {
    wf1Target     = d_avg;
    wf1HaveTarget = true;
    wf1Integral   = 0;
    lastWf1Ms     = now;
  }

  errorDistance = d_avg - wf1Target;

  float dt = (now - lastWf1Ms) / 1000.0;
  lastWf1Ms = now;

  wf1Integral += errorDistance * dt;
  wf1Integral = constrain(wf1Integral, -I_MAX, I_MAX);   // anti-windup

  correction = K_PD * errorDistance
             + K_PH * errorHeading
             + K_I  * wf1Integral;
}

// =====================================
// WALL FOLLOW 2: heading + fixed distance (I on distance)
// =====================================
static float         wf2Integral = 0;   // cm * s
static unsigned long lastWf2Ms   = 0;

// Call once when entering WALL_FOLLOW_2
void resetWallFollow2() {
  wf2Integral = 0;
  lastWf2Ms   = millis();
}

void wallFollow2() {
  const float K_PD  = 5;    // local
  const float K_PH  = 2.5;    // local
  const float K_I   = 1;    // local, start small
  const float I_MAX = 40.0;   // clamp on integral (cm*s)

  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  // bad reading: heading only
  if (ultraRightFrontCm < 0 || ultraRightBackCm < 0) {
    errorDistance = 0;
    correction = K_PH * errorHeading;
    return;
  }

  float d_avg = (ultraRightFrontCm + ultraRightBackCm) / 2.0;
  errorDistance = d_avg - DISTANCE_THRESHOLD;

  unsigned long now = millis();
  float dt = (now - lastWf2Ms) / 1000.0;
  lastWf2Ms = now;

  wf2Integral += errorDistance * dt;
  wf2Integral = constrain(wf2Integral, -I_MAX, I_MAX);   // anti-windup

  correction = K_PD * errorDistance
             + K_PH * errorHeading
             + K_I  * wf2Integral;
}

// =====================================
// 90 DEGREE TURN (timed version)
// Call every loop while turning. Returns true when the turn is finished.
// =====================================
bool turn90() {
  static unsigned long startMs = 0;
  if (startMs == 0) startMs = millis();

  turnLeftInPlace();

  // ignore the check for the first 400 ms so we leave the old wall first
  if (millis() - startMs < 400) return false;

  if (fabs(ultraRightFrontCm - ultraRightBackCm) < 2.0) {
    stopMotors();
    startMs = 0;   // reset for next turn
    return true;
  }
  return false;
}