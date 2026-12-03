// LEGS 0-3 as one generic wall-follow leg (PID on the right wall).
// Leg index = heading index: 0 = east, 1 = north, 2 = west, 3 = south.
//   leg 0: east,  y=0.25 (south wall)  ends at x=1.25  -> WP1 at the end
//   leg 1: north, x=1.25 (east wall)   ends at y=1.25  -> WP1 mid-leg, WP2 at the end
//   leg 2: west,  y=1.25 (north wall)  ends at x=0.25  -> WP2 mid-leg
//   leg 3: south, x=0.25 (west wall)   ends at y=0.25  -> WP3 mid-leg
//
// Stops are decided by the POSE: we compare pose.x / pose.y with the real waypoint
// coordinates and stop when the remaining distance along the heading reaches ~0.
// (No dead reckoning any more.)

//                           L0     L1     L2     L3
const float LEG_HOLD[4] = { 25.0, 25.0, 25.0, 25.0 };  // cm kept from the right wall
const float LEG_KP[4]   = { 1.0, 1.0, 1.0, 1.0 };
const float LEG_KI[4]   = { 0.5, 0.5, 0.5, 0.5 };
const float LEG_KD[4]   = { 0.5, 0.5, 0.5, 0.5 };

// Waypoints in meters (index 0..2 = WP1..WP3)
const float WP_X[3] = { 1.25, 1.25, 0.25 };
const float WP_Y[3] = { 0.25, 1.25, 0.75 };

// Where each leg ends (the ring corner), meters
const float LEG_END_X[4] = { 1.25, 1.25, 0.25, 0.25 };
const float LEG_END_Y[4] = { 0.25, 1.25, 1.25, 0.25 };

// Waypoints on each leg (-1 = none)
const int MID_WP[4] = { -1, 0, 1, 2 };   // reached mid-leg, when the pose gets there
const int END_WP[4] = {  0, 1, -1, -1 }; // reached at the end of the leg

const float MAX_CORR = 40.0;
const float MAX_I = 20.0;
const int HITS = 2;                      // fresh front readings in a row that confirm a stop
const unsigned long PID_MS = 80;         // PID period (right sensors update about every 80 ms)
const unsigned long FRONT_LOST_MS = 800; // no valid front echo for this long -> stop the leg (safety)

const float SLOW_CM = 45.0;        // start slowing when the next stop is this close
const float SLOW_SCALE_MIN = 0.65; // speed factor right at the stop (ramps down linearly)
const float LEAD_CM = 1.5;         // stop this much early to cover braking/coasting (TUNE)

static int hitsMid, hitsEnd;
static unsigned int seenSeq;
static float integ, prevErr;
static bool havePrev;
static unsigned long lastPidMs;

void startLeg(unsigned long now) {
  hitsMid = 0;
  hitsEnd = 0;
  seenSeq = ultraFrontSeq;
  integ = 0;
  prevErr = 0;
  havePrev = false;
  correction = 0;
  lastPidMs = now;
}

// Continue the same leg after a mid-leg waypoint
void resumeLeg(unsigned long now) {
  hitsMid = 0;
  hitsEnd = 0;
  seenSeq = ultraFrontSeq;
  havePrev = false;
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

// Call every loop while driving leg i. Returns LEG_RUN / LEG_WP_MID / LEG_WP_END / LEG_END.
int wallFollow(int i, unsigned long now) {
  // Safety: front sensor has gone blind, don't drive on without position information
  if (now - ultraFrontMs > FRONT_LOST_MS) return LEG_END;

  // distance still to go to the end of the leg, and to the mid-leg waypoint (if any pending)
  float remEnd = remainingCm(LEG_END_X[i], LEG_END_Y[i], i);

  int  wMid = MID_WP[i];
  bool midPending = (wMid >= 0 && !visited[wMid]);
  float remMid = midPending ? remainingCm(WP_X[wMid], WP_Y[wMid], i) : 1000.0;

  // slow down smoothly towards whichever stop comes first
  float nearest = min(remEnd, remMid);
  if (nearest < 0) nearest = 0;
  speedScale = (nearest >= SLOW_CM)
             ? 1.0
             : SLOW_SCALE_MIN + (1.0 - SLOW_SCALE_MIN) * (nearest / SLOW_CM);

  holdRight(now, LEG_HOLD[i], LEG_KP[i], LEG_KI[i], LEG_KD[i]);

  // debounce on FRESH front echoes only (not on loop iterations)
  if (ultraFrontSeq != seenSeq) {
    seenSeq = ultraFrontSeq;
    hitsMid = (midPending && remMid <= LEAD_CM) ? hitsMid + 1 : 0;
    hitsEnd = (remEnd <= LEAD_CM) ? hitsEnd + 1 : 0;
  }

  // waypoint in the middle of the leg
  if (midPending && hitsMid >= HITS) {
    curWp = wMid;
    return LEG_WP_MID;
  }

  // end of the leg
  if (hitsEnd >= HITS) {
    int w = END_WP[i];
    if (w >= 0 && !visited[w]) {
      curWp = w;
      return LEG_WP_END;
    }
    return LEG_END;
  }
  return LEG_RUN;
}