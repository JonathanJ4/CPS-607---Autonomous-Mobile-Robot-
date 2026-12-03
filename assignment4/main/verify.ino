// After stopping at a waypoint: compare the POSE with the waypoint and nudge if off.
// Works for end-of-leg and mid-leg waypoints (position along the heading comes from the
// front ultrasonic; position across the heading is held by the wall-follow PID).
const float         TOL_CM           = 1.5;    // accepted error along the heading
const unsigned long VERIFY_SETTLE_MS = 300;    // wait for fresh ultrasonic readings after a stop
const int           NUDGE_PWM        = 80;
const float         NUDGE_MS_PER_CM  = 40.0;   // nudge length per cm of error (TUNE)
const unsigned long NUDGE_MIN_MS     = 40;
const unsigned long NUDGE_MAX_MS     = 150;
const int           MAX_NUDGES       = 4;

static int           nudges;
static bool          nudging;
static unsigned long vStart;
static unsigned long nudgeMs;

void startVerify(unsigned long now) {
  nudges = 0;
  nudging = false;
  vStart = now;
}

// w = waypoint index, h = heading index. Returns true when the position is confirmed (or we gave up)
bool verifyStop(int w, int h, unsigned long now) {
  if (nudging) {
    if (now - vStart >= nudgeMs) {
      stopMotors();
      nudging = false;
      vStart = now;           // settle again before re-checking
    }
    return false;
  }

  if (now - vStart < VERIFY_SETTLE_MS) return false;
  if (now - ultraFrontMs > 400) return true;               // no fresh front echo, can't check, accept

  float err = remainingCm(WP_X[w], WP_Y[w], h);            // + = short of it, - = overshot
  if (fabs(err) <= TOL_CM || nudges >= MAX_NUDGES) return true;

  nudges++;
  nudging = true;
  vStart = now;
  nudgeMs = constrain((unsigned long)(fabs(err) * NUDGE_MS_PER_CM), NUDGE_MIN_MS, NUDGE_MAX_MS);
  if (err > 0) moveForward(NUDGE_PWM, NUDGE_PWM);
  else         moveBackward(NUDGE_PWM);
  return false;
}