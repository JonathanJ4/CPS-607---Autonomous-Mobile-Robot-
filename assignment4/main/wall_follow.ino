const float WF1_TARGET_CM      = 5.0;    // wallFollow1 target distance (cm). 5 = close enough that the
                                         // first wall already ends in a corner (IR can read it)
const float DISTANCE_THRESHOLD = 5.0;    // wallFollow2 target distance (cm)

// Read by the printing code
float errorDistance = 0;
float errorHeading  = 0;

// =====================================
// WALL FOLLOW 1: heading + fixed distance (PI on both)
// =====================================
static float         wf1IntDist  = 0;       // cm * s
static float         wf1IntHead  = 0;       // cm * s
static unsigned long lastWf1Ms   = 0;
static bool          wf1Started  = false;

// Call to restart the integrals (e.g. if you re-enter this state)
void resetWallFollow1() {
  wf1IntDist = 0;
  wf1IntHead = 0;
  wf1Started = false;
}

void wallFollow1() {
  const float K_PD   = 1;      // local, distance P
  const float K_PH   = 5;     // local, heading P
  const float K_ID   = 0.01;      // local, distance I
  const float K_IH   = 0.5;    // local, heading I (start small)
  const float I_MAX_D = 20.0;  // clamp on distance integral
  const float I_MAX_H = 20.0;  // clamp on heading integral

  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  // bad reading: heading P only, integrals untouched
  if (ultraRightFrontCm < 0 || ultraRightBackCm < 0) {
    errorDistance = 0;
    correction = K_PH * errorHeading;
    return;
  }

  float d_avg = (ultraRightFrontCm + ultraRightBackCm) / 2.0;
  errorDistance = d_avg - WF1_TARGET_CM;

  unsigned long now = millis();
  if (!wf1Started) {            // first valid call: start the timer, skip the huge dt
    wf1Started = true;
    lastWf1Ms  = now;
  }
  float dt = (now - lastWf1Ms) / 1000.0;
  lastWf1Ms = now;

  wf1IntDist += errorDistance * dt;
  wf1IntDist  = constrain(wf1IntDist, -I_MAX_D, I_MAX_D);   // anti-windup

  wf1IntHead += errorHeading * dt;
  wf1IntHead  = constrain(wf1IntHead, -I_MAX_H, I_MAX_H);   // anti-windup

  correction = K_PD * errorDistance + K_PH * errorHeading
             + K_ID * wf1IntDist    + K_IH * wf1IntHead;
}

// =====================================
// WALL FOLLOW 2: heading + fixed distance (PI on both)
// =====================================
static float         wf2IntDist = 0;   // cm * s
static float         wf2IntHead = 0;   // cm * s
static unsigned long lastWf2Ms  = 0;

// Call once when entering WALL_FOLLOW_2
void resetWallFollow2() {
  wf2IntDist = 0;
  wf2IntHead = 0;
  lastWf2Ms  = millis();
}

void wallFollow2() {
  const float K_PD   = 2;      // local, distance P
  const float K_PH   = 3;      // local, heading P
  const float K_ID   = 0.5;      // local, distance I
  const float K_IH   = 0.5;      // local, heading I (start small)
  const float I_MAX_D = 20.0;  // clamp on distance integral
  const float I_MAX_H = 20.0;  // clamp on heading integral

  errorHeading = ultraRightFrontCm - ultraRightBackCm;

  // bad reading: heading P only, integrals untouched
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

  wf2IntDist += errorDistance * dt;
  wf2IntDist  = constrain(wf2IntDist, -I_MAX_D, I_MAX_D);   // anti-windup

  wf2IntHead += errorHeading * dt;
  wf2IntHead  = constrain(wf2IntHead, -I_MAX_H, I_MAX_H);   // anti-windup

  correction = K_PD * errorDistance + K_PH * errorHeading
             + K_ID * wf2IntDist    + K_IH * wf2IntHead;
}

// =====================================
// 90 DEGREE TURN (burst version)
// Spin for a short burst, stop and let the sensors settle, check, repeat.
// Call every loop while turning. Returns true when the turn is finished.
// =====================================
bool turn90() {
  const unsigned long BURST_MS   = 120;   // motors on
  const unsigned long PAUSE_MS   = 250;   // motors off, wait for fresh readings
  const int           MIN_BURSTS = 2;     // skip the alignment check for the first bursts
                                          // (still parallel to the old wall)

  static bool          bursting   = true;
  static unsigned long phaseMs    = 0;
  static int           burstCount = 0;
  static bool          started    = false;
  static unsigned long turnStartMs = 0;
  const unsigned long  TURN_TIMEOUT_MS = 6000;   // give up waiting for "parallel" after this

  unsigned long now = millis();
  if (!started) {
    started    = true;
    turnStartMs = now;
    bursting   = true;
    burstCount = 0;
    phaseMs    = now;
  }

  if (bursting) {
    turnLeftInPlace();
    if (now - phaseMs >= BURST_MS) {
      stopMotors();
      bursting = false;
      phaseMs  = now;
      burstCount++;
    }
    return false;
  }

  // pause phase: motors are off
  stopMotors();
  if (now - phaseMs < PAUSE_MS) return false;

  // settled: check alignment (only with valid readings, and after the first bursts)
  bool valid = ultraRightFrontCm > 0 && ultraRightBackCm > 0;
  if ((valid && burstCount >= MIN_BURSTS &&
       fabs(ultraRightFrontCm - ultraRightBackCm) < 2.0) ||
      (burstCount >= MIN_BURSTS && now - turnStartMs > TURN_TIMEOUT_MS)) {
    started = false;   // reset for next turn
    return true;
  }

  // not aligned yet: next burst
  bursting = true;
  phaseMs  = now;
  return false;
}