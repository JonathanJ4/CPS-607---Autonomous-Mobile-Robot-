// POSE ESTIMATION
// The arena is a known 1.5 m square, so the walls give an absolute fix:
//   - front ultrasonic  -> position along the heading   (absolute, drift free)
//   - right ultrasonics -> position across the heading  (absolute, drift free)
// Between two front echoes the robot keeps moving, and the median filter adds one
// more ping period of delay. We cancel both by predicting the front distance forward
// with the estimated forward speed, so pose.x / pose.y are "now" estimates, not stale ones.
// The estimated speed comes from the front readings themselves (no calibration needed).

const int   SP_N          = 6;      // samples in the speed window (~200 ms)
const float SP_ALPHA      = 0.3;    // low-pass on the speed estimate
const float PRED_MAX_MS   = 120.0;  // never predict further ahead than this
const float PRED_MAX_CM   = 3.0;    // ...or further than this

static float        spT[SP_N];      // timestamps (ms)
static float        spD[SP_N];      // front center-to-wall distance (cm)
static int          spCount = 0;
static unsigned int spSeq   = 0;

// nearest of the 4 headings: 0..3 = east, north, west, south
int headingIndex() {
  return ((int)((pose.theta + 45.0) / 90.0)) % 4;
}

// Forward speed from consecutive front readings. Distance to the wall shrinks as we drive.
static void updateForwardSpeed() {
  if (!isDriving()) {                 // not moving: speed is 0, forget the old window
    vFwdCmps = 0;
    spCount  = 0;
    spSeq    = ultraFrontSeq;
    return;
  }
  if (ultraFrontSeq == spSeq || ultraFrontCm <= 0) return;   // nothing new
  spSeq = ultraFrontSeq;

  if (spCount == SP_N) {              // slide the window
    for (int k = 1; k < SP_N; k++) { spT[k - 1] = spT[k]; spD[k - 1] = spD[k]; }
    spCount--;
  }
  spT[spCount] = (float)ultraFrontMs;
  spD[spCount] = ultraFrontCm + FRONT_OFFSET_CM;
  spCount++;

  float target;
  if (spCount >= 4) {
    float dt = spT[spCount - 1] - spT[0];
    target = (dt > 0) ? (spD[0] - spD[spCount - 1]) / dt * 1000.0 : vFwdCmps;
  } else {
    target = CRUISE_CMPS * speedScale;   // not enough samples yet: use the prior
  }
  vFwdCmps += SP_ALPHA * (target - vFwdCmps);
  vFwdCmps = constrain(vFwdCmps, 0.0, 2.0 * CRUISE_CMPS);
}

// Predicted robot-center-to-front-wall distance (cm) at time `now`, -1 if no echo yet
float frontCenterNowCm(unsigned long now) {
  if (ultraFrontCm <= 0) return -1;
  float shift = 0;
  if (vFwdCmps > 0) {
    float age = (float)(now - ultraFrontMs);
    if (age > PRED_MAX_MS) age = PRED_MAX_MS;
    shift = vFwdCmps * (age + FRONT_LAG_MS) / 1000.0;
    if (shift > PRED_MAX_CM) shift = PRED_MAX_CM;
  }
  return ultraFrontCm + FRONT_OFFSET_CM - shift;
}

// Distance (cm) still to travel along heading h to reach the point (tx, ty) in meters.
// Positive = still ahead, negative = already passed.
float remainingCm(float tx, float ty, int h) {
  float dx = tx - pose.x;
  float dy = ty - pose.y;
  switch (h) {
    case 0:  return  dx * 100.0;
    case 1:  return  dy * 100.0;
    case 2:  return -dx * 100.0;
    default: return -dy * 100.0;
  }
}

// Updates pose.x / pose.y, using the heading to know which wall each sensor is looking at.
void sensePose(unsigned long now) {
  int h = headingIndex();

  updateForwardSpeed();

  // front sensor: position along the heading
  float dF = frontCenterNowCm(now);
  if (dF > 0) {
    float d = dF / 100.0;
    switch (h) {
      case 0: pose.x = ARENA_M - d; break;
      case 1: pose.y = ARENA_M - d; break;
      case 2: pose.x = d;           break;
      case 3: pose.y = d;           break;
    }
  }

  // right sensors (average of front and back): position across the heading
  if (ultraRightFrontCm > 0 && ultraRightBackCm > 0) {
    float r = ((ultraRightFrontCm + ultraRightBackCm) / 2.0 + RIGHT_OFFSET_CM) / 100.0;
    switch (h) {
      case 0: pose.y = r;           break;
      case 1: pose.x = ARENA_M - r; break;
      case 2: pose.y = ARENA_M - r; break;
      case 3: pose.x = r;           break;
    }
  }

  pose.x = constrain(pose.x, 0.0, ARENA_M);
  pose.y = constrain(pose.y, 0.0, ARENA_M);
}