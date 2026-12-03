static bool wpAtEnd = false;  // the waypoint we stopped at ends the leg

// ----- corner finding -----
const float FRONT_TURN_CM = 15.0;           // find phase 1 -> stop at the first wall (raw sensor reading)
const float FRONT_STOP_CM = 15.0;           // find phase 2 -> corner reached (lower it to get closer)
const float CORNER_RIGHT_CM = 8.0;          // right wall closer than this at the first wall = already in a corner
const unsigned long FIND_PAUSE_MS = 1000;   // settle time at the first wall
static unsigned long findPauseUntil = 0;

static bool frontBelow(float cm) {
  return ultraFrontCm > 0 && ultraFrontCm < cm;
}

static bool allVisited() {
  return visited[0] && visited[1] && visited[2];
}

void updateFsm(unsigned long now) {
  switch (state) {

    // ===== find a corner =====
    case S_FIND_WF1:
      wallFollow1();
      driveWithCorrection();
      if (frontBelow(FRONT_TURN_CM)) {
        stopMotors();
        bool rightOk = ultraRightFrontCm > 0 && ultraRightBackCm > 0;
        float r = (ultraRightFrontCm + ultraRightBackCm) / 2.0;
        if (rightOk && r < CORNER_RIGHT_CM) {
          // right wall already close + front wall ahead = we ARE in a corner.
          // Skip the second wall completely.
          state = S_IDENTIFY;
        } else {
          // not in a corner yet: old behaviour, turn and follow the next wall
          findPauseUntil = now + FIND_PAUSE_MS;
          state = S_FIND_TURN;
        }
      }
      break;

    case S_FIND_TURN:
      if (now < findPauseUntil) {   // non-blocking pause
        stopMotors();
        break;
      }
      if (turn90()) {               // pose isn't known yet, so no heading update
        resetWallFollow2();
        state = S_FIND_WF2;
      }
      break;

    case S_FIND_WF2:
      wallFollow2();
      driveWithCorrection();
      if (frontBelow(FRONT_STOP_CM)) {
        stopMotors();
        state = S_IDENTIFY;         // in the corner: hand over to the normal routine
      }
      break;

    // ===== normal routine =====
    case S_IDENTIFY:
      identifyCorner();
      startTurn90();
      state = S_TURN;
      break;

    case S_TURN:
      if (updateTurn90(now)) {
        applyTurnToHeading();
        leg = headingIndex();       // heading picks the leg: east 0, north 1, west 2, south 3
        startLeg(now);
        state = S_DRIVE;
      }
      break;

    case S_DRIVE: {
      int r = wallFollow(leg, now);
      if (r == LEG_RUN) break;

      if (r != LEG_END && USE_ACTIVE_BRAKE) brakeMotors();   // stop firmly at waypoints
      else stopMotors();
      if (r == LEG_END) {  // no waypoint here, turn to the next leg
        startTurn90();
        state = S_TURN;
      } else {             // waypoint reached (mid-leg or end): verify position first
        wpAtEnd = (r == LEG_WP_END);
        startVerify(now);
        state = S_VERIFY;
      }
      break;
    }

    case S_VERIFY:
      if (verifyStop(curWp, leg, now)) {
        stopMotors();
        arriveStart = now;  // the 3 s starts once position is confirmed
        state = S_ARRIVED;
      }
      break;

    case S_ARRIVED:
      stopMotors();
      if (now - arriveStart >= WAIT_MS) {
        visited[curWp] = true;
        if (allVisited()) {
          state = S_DONE;
        } else if (wpAtEnd) {  // waypoint at the end of the leg: turn
          startTurn90();
          state = S_TURN;
        } else {               // waypoint mid-leg: keep driving
          resumeLeg(now);
          state = S_DRIVE;
        }
      }
      break;

    case S_DONE:
      stopMotors();
      break;
  }
}