// =====================================================================
// STATE: WALL_APPROACH_2
// Same as approach 1 but ALSO holds 5 cm from the right wall:
//   correction = KH * heading_error + KD * (distance - 5 cm)
// Stops at front US = 5 cm (we are in a corner). While following, the
// right IR votes the colour of the wall on the right.
// =====================================================================
const float WA2_STOP_CM   = 5.0;
const float WA2_LEAD_CM   = 1.0;
const float WA2_SLOW_CM   = 25.0;
const float WA2_RIGHT_REF = 5.0;    // cm to hold from the right wall
const int   WA2_FAST_PWM  = 150;
const int   WA2_SLOW_PWM  = 100;
const float WA2_KH        = 150.0;  // PWM per rad
const float WA2_KD        = 4.0;    // PWM per cm of distance error
const int   WA2_CORR_MAX  = 60;
const float WA2_RIGHT_MAX = 60.0;
const float WA2_VOTE_BAND = 2.0;    // vote right IR only when within this of the ref
const unsigned long WA2_TIMEOUT_MS = 15000;

unsigned long wa2T0 = 0;
float wa2LastFront = 999;
float wa2LastRight = 5.0;
int   wa2White = 0, wa2Total = 0;

void wa2Enter() {
  wa2T0 = millis();
  wa2LastFront = 999;
  wa2White = wa2Total = 0;
}

// call every loop; returns true when finished
bool wa2Update() {
  float f = frontDist();
  if (ussFront() >= 0) wa2LastFront = ussFront();
  bool echoLostAtWall = (ussFront() < 0 && wa2LastFront < 15.0);

  if (f <= WA2_STOP_CM + WA2_LEAD_CM || echoLostAtWall || millis() - wa2T0 > WA2_TIMEOUT_MS) {
    stopMotors();
    return true;
  }

  int corr = 0;                                    // + = turn right
  if (rightWallValid(WA2_RIGHT_MAX)) {
    float d = rightWallDist();
    wa2LastRight = d;
    corr = (int)(WA2_KH * rightWallAngle() + WA2_KD * (d - WA2_RIGHT_REF));
    corr = constrain(corr, -WA2_CORR_MAX, WA2_CORR_MAX);
    if (fabs(d - WA2_RIGHT_REF) < WA2_VOTE_BAND) {
      wa2Total++;
      if (irRightIsWhite()) wa2White++;
    }
  }
  int base = (f < WA2_SLOW_CM) ? WA2_SLOW_PWM : WA2_FAST_PWM;
  moveForward(base + corr, base - corr);
  return false;
}

// results for identify.ino
bool  wa2RightWhite()    { return wa2Total > 0 && wa2White * 2 > wa2Total; }
int   wa2IrVotes()       { return wa2Total; }
float wa2LastRightDist() { return wa2LastRight; }