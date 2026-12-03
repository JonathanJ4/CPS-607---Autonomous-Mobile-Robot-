// CORNERS 1-4 as one generic wall-follow leg (PID on the right wall).
// Index 0..3 = corner 1..4.
//   corner 1: east,  y=0.25 (south wall)  ends at x=1.25  -> WP1 at the end
//   corner 2: north, x=1.25 (east wall)   ends at y=1.25  -> WP1 mid-leg (s=25), WP2 at the end
//   corner 3: west,  y=1.25 (north wall)  ends at x=0.25  -> WP2 mid-leg (s=25)
//   corner 4: south, x=0.25 (west wall)   ends at y=0.25  -> WP3 mid-leg (s=75)
//
// s = distance along the leg in cm, from the start of the wall:
//   corner 2: s = y,  corner 3: s = 150 - x,  corner 4: s = 150 - y

//                           C1     C2     C3     C4
const float LEG_HOLD[4] = { 25.0, 25.0, 25.0, 25.0 };  // cm kept from the right wall
const float LEG_STOP[4] = { 25.0, 25.0, 25.0, 25.0 };  // front distance that ends the leg
const float LEG_KP[4] = { 1.0, 1.0, 1.0, 1.0 };
const float LEG_KI[4] = { 0.5, 0.5, 0.5, 0.5 };
const float LEG_KD[4] = { 0.5, 0.5, 0.5, 0.5 };

// Waypoints on each leg (index 0..2 = WP1..WP3, -1 = none)
const int MID_WP[4] = { -1, 0, 1, 2 };                // reached mid-leg...
const float MID_WP_S[4] = { 0.0, 25.0, 25.0, 75.0 };  // ...when s reaches this (cm)
const int END_WP[4] = { 0, 1, -1, -1 };               // reached at the front stop

// Where s starts at the beginning of a leg (cm)
const float CORNER_S_CM = 5.0;  // first leg: robot starts in the corner
const float NEXT_S_CM = 25.0;   // later legs: robot just stopped 25 cm from a wall

const float MAX_CORR = 40.0;
const float MAX_I = 20.0;
const int HITS = 3;
const unsigned long PID_MS = 100;  // PID period (ultrasonics update about every 100 ms)

const float SLOW_CM = 45.0;  // start slowing when the front wall is this close
const float SLOW_SCALE = 0.7;
const float LEAD_CM = 2.0;  // stop this much early to cover the lag (TUNE)


static int hits;
static float integ, prevErr, travel;
static bool havePrev;
static unsigned long lastMs, lastPidMs;

void startLeg(unsigned long now, bool fromCorner) {
  hits = 0;
  integ = 0;
  prevErr = 0;
  havePrev = false;
  correction = 0;
  lastMs = now;
  lastPidMs = now;
  travel = fromCorner ? CORNER_S_CM : NEXT_S_CM;
}

// Continue the same leg after a mid-leg waypoint (keeps travel)
void resumeLeg(unsigned long now) {
  hits = 0;
  havePrev = false;
  lastMs = now;
  lastPidMs = now;
}

static void holdRight(unsigned long now, float hold, float kp, float ki, float kd) {
  if (now - lastPidMs >= PID_MS && ultraRightFrontCm > 0 && ultraRightBackCm > 0) {
    float dt = (now - lastPidMs) / 1000.0;
    lastPidMs = now;

    float dist = (ultraRightFrontCm + ultraRightBackCm) / 2.0 + RIGHT_OFFSET_CM;
    float err = dist - hold;

    float iTerm = 0;
    if (ki > 0) {
      integ += err * dt;
      iTerm = constrain(ki * integ, -MAX_I, MAX_I);
      integ = iTerm / ki;  // anti-windup
    }

    float dTerm = 0;
    if (havePrev) dTerm = kd * (err - prevErr) / dt;
    prevErr = err;
    havePrev = true;

    correction = constrain(kp * err + iTerm + dTerm, -MAX_CORR, MAX_CORR);
  }
  driveWithCorrection();
}

static bool frontReached(float stop) {
  if (ultraFrontCm > 0 && ultraFrontCm + FRONT_OFFSET_CM <= stop) hits++;
  else hits = 0;
  return hits >= HITS;
}

// Call every loop while driving leg i. Returns LEG_RUN / LEG_WP_MID / LEG_WP_END / LEG_END.
int wallFollow(int i, unsigned long now) {
  // dead reckoning must account for the reduced speed
  travel += CRUISE_CMPS * speedScale * (now - lastMs) / 1000.0;
  lastMs = now;

  speedScale = (ultraFrontCm > 0 && ultraFrontCm + FRONT_OFFSET_CM <= SLOW_CM) ? SLOW_SCALE : 1.0;

  holdRight(now, LEG_HOLD[i], LEG_KP[i], LEG_KI[i], LEG_KD[i]);

  // waypoint in the middle of the leg
  int w = MID_WP[i];
  if (w >= 0 && !visited[w] && travel >= MID_WP_S[i]) {
    curWp = w;
    return LEG_WP_MID;
  }

  // front stop: end of the leg
  if (frontReached(LEG_STOP[i])) {
    w = END_WP[i];
    if (w >= 0 && !visited[w]) {
      curWp = w;
      return LEG_WP_END;
    }
    return LEG_END;
  }
  return LEG_RUN;
}