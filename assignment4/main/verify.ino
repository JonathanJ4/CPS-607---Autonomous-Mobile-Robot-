// After stopping at an end-of-leg waypoint: confirm the front distance, nudge if off.
const float         TOL_CM           = 2.0;    // accepted error
const unsigned long VERIFY_SETTLE_MS = 400;    // wait for fresh ultrasonic readings
const unsigned long NUDGE_MS         = 80;     // length of one nudge
const int           NUDGE_PWM        = 80;
const int           MAX_NUDGES       = 3;

static int           nudges;
static bool          nudging;
static unsigned long vStart;

void startVerify(unsigned long now) {
  nudges = 0;
  nudging = false;
  vStart = now;
}

// Returns true when the position is confirmed (or we gave up)
bool verifyEnd(int i, unsigned long now) {
  if (nudging) {
    if (now - vStart >= NUDGE_MS) {
      stopMotors();
      nudging = false;
      vStart = now;           // settle again before re-checking
    }
    return false;
  }

  if (now - vStart < VERIFY_SETTLE_MS) return false;
  if (ultraFrontCm < 0) return true;                       // can't check, accept

  float err = ultraFrontCm + FRONT_OFFSET_CM - LEG_STOP[i];   // + = short of it, - = overshot
  if (fabs(err) <= TOL_CM || nudges >= MAX_NUDGES) return true;

  nudges++;
  nudging = true;
  vStart = now;
  if (err > 0) moveForward(NUDGE_PWM, NUDGE_PWM);
  else         moveBackward(NUDGE_PWM);
  return false;
}