static bool firstLeg = true;  // first leg after the corner start (starts 5 cm from the wall)
static bool wpAtEnd = false;  // the waypoint we stopped at ends the leg

static bool allVisited() {
  return visited[0] && visited[1] && visited[2];
}

void updateFsm(unsigned long now) {
  switch (state) {
    case S_IDENTIFY:
      identifyCorner();
      firstLeg = true;
      startTurn90();
      state = S_TURN;
      break;

    case S_TURN:
      if (updateTurn90(now)) {
        applyTurnToHeading();
        // heading picks the leg: east 0, north 1, west 2, south 3
        leg = ((int)((pose.theta + 45.0) / 90.0)) % 4;
        startLeg(now, firstLeg);
        firstLeg = false;
        state = S_DRIVE;
      }
      break;

    case S_DRIVE: {
      int r = wallFollow(leg, now);
      if (r == LEG_RUN) break;

      stopMotors();
      if (r == LEG_END) {  // no waypoint here, turn to the next leg
        startTurn90();
        state = S_TURN;
      } else {  // waypoint reached
        wpAtEnd = (r == LEG_WP_END);
        if (wpAtEnd) {  // end-of-leg: verify position first
          startVerify(now);
          state = S_VERIFY;
        } else {  // mid-leg: can't verify, just wait
          arriveStart = now;
          state = S_ARRIVED;
        }
      }
      break;
    }

    case S_VERIFY:
      if (verifyEnd(leg, now)) {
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
        } else {  // waypoint mid-leg: keep driving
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