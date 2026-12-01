// =====================================================================
// STATE: WALL_APPROACH_1
// Drive forward, hold heading 0 (parallel to the right wall) with a P
// controller on the two right ultrasonics, stop when front US reaches 5 cm.
// Also collects front-IR votes near the wall as a backup wall colour.
// Uses only: ussFront/frontDist/rightWall*/irFrontIsWhite + motors.
// =====================================================================
const float WA1_STOP_CM   = 5.0;    // stop distance (front US)
const float WA1_LEAD_CM   = 1.0;    // stop early to cover lag / coasting
const float WA1_SLOW_CM   = 25.0;   // slow down inside this
const int   WA1_FAST_PWM  = 150;
const int   WA1_SLOW_PWM  = 100;
const float WA1_KH        = 150.0;  // PWM per rad of heading error
const int   WA1_CORR_MAX  = 60;     // PWM clamp on steering correction
const float WA1_RIGHT_MAX = 150.0;  // trust right pair up to this range (random start)
const float WA1_IR_CM     = 12.0;   // collect IR votes closer than this
const unsigned long WA1_TIMEOUT_MS = 15000;

unsigned long wa1T0 = 0;
float wa1LastFront = 999;
int   wa1White = 0, wa1Total = 0;

void wa1Enter() {
  wa1T0 = millis();
  wa1LastFront = 999;
  wa1White = wa1Total = 0;
}

// call every loop; returns true when finished
bool wa1Update() {
  float f = frontDist();
  if (ussFront() >= 0) wa1LastFront = ussFront();
  bool echoLostAtWall = (ussFront() < 0 && wa1LastFront < 15.0);

  if (f <= WA1_STOP_CM + WA1_LEAD_CM || echoLostAtWall || millis() - wa1T0 > WA1_TIMEOUT_MS) {
    stopMotors();
    return true;
  }

  if (f < WA1_IR_CM) { wa1Total++; if (irFrontIsWhite()) wa1White++; }

  int corr = 0;                                    // + = left wheel faster = turn right
  if (rightWallValid(WA1_RIGHT_MAX)) {
    corr = (int)(WA1_KH * rightWallAngle());       // nose away from wall -> turn right
    corr = constrain(corr, -WA1_CORR_MAX, WA1_CORR_MAX);
  }
  int base = (f < WA1_SLOW_CM) ? WA1_SLOW_PWM : WA1_FAST_PWM;
  moveForward(base + corr, base - corr);           // (left, right)
  return false;
}

// results for identify.ino
bool wa1WallWhite() { return wa1Total > 0 && wa1White * 2 > wa1Total; }
int  wa1IrVotes()   { return wa1Total; }