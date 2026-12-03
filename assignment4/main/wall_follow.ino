// =====================================
// WALL FOLLOW - cascaded PID, wall on the RIGHT
//   outer: distance error -> desired heading offset (deg)
//   inner: heading error (from d1-d2) -> wheel correction (PWM)
// Defines `correction` (motors tab declares it extern and uses it
// in driveWithCorrection()).
// Sign: correction > 0 => left wheel faster => turns RIGHT (toward the wall).
// =====================================

extern float ultraRightFrontCm, ultraRightBackCm;


// ---- tuning ----
static const float KP_HDG        = 3.0;     // PWM per degree of heading error
static const float KI_HDG        = 0.0;
static const float KD_HDG        = 1.0;
static const float K_DIST        = 1.0;     // degrees of heading offset per cm of distance error
static const float HDG_LIMIT_DEG = 20.0;    // max heading offset commanded by the distance loop
static const float CORR_LIMIT    = 50.0;    // max |correction| in PWM
static const unsigned long PID_PERIOD_MS = 40;

static float setpointCm = 10.0;             // desired RIGHT SENSOR reading
static float wfIntegral = 0.0, wfPrevErr = 0.0;
static unsigned long wfLastMs = 0;

// sensorCm = what the right ultrasonics should read (centre-to-wall minus RIGHT_OFFSET_CM)
void wallFollowStart(float sensorCm, unsigned long now) {
  setpointCm = sensorCm;
  wfIntegral = 0.0;
  wfPrevErr  = 0.0;
  wfLastMs   = now;
  correction = 0;
}

void wallFollowUpdate(unsigned long now) {
  if (now - wfLastMs < PID_PERIOD_MS) return;
  float dt = (now - wfLastMs) / 1000.0;
  wfLastMs = now;

  // no usable right reading: drive straight rather than guess
  if (ultraRightFrontCm < 0 || ultraRightBackCm < 0) {
    correction = 0;
    driveWithCorrection();
    return;
  }

  float hdg  = atan2(ultraRightFrontCm - ultraRightBackCm, ULTRA_SPACING_CM) * 180.0 / PI;
  float dist = (ultraRightFrontCm + ultraRightBackCm) / 2.0;

  // too far from wall -> want nose pointed toward the wall (negative offset)
  float hdgDes = constrain(-K_DIST * (dist - setpointCm), -HDG_LIMIT_DEG, HDG_LIMIT_DEG);

  float e = hdg - hdgDes;
  wfIntegral = constrain(wfIntegral + e * dt, -20.0, 20.0);
  float d = (e - wfPrevErr) / dt;
  wfPrevErr = e;

  correction = constrain(KP_HDG * e + KI_HDG * wfIntegral + KD_HDG * d, -CORR_LIMIT, CORR_LIMIT);
  driveWithCorrection();
}