// States

void updateFsm(unsigned long now) {
  switch (state) {
    case S_IDENTIFY:
      identifyCorner();          // sets pose
      delay(100);
      startTurn90();
      state = S_TURN;
      break;

    case S_TURN:
      if (updateTurn90(now)) {   // true when finished
        applyTurnToHeading();    // theta += 90 (left turn)
        state = S_DONE;
      }
      break;

    case S_DONE:
      stopMotors();
      break;
  }
}