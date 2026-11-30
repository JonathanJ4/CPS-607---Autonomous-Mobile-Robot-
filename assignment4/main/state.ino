// =====================================
// STATE MACHINE - decides WHEN to switch only
// WALL_FOLLOW -> IDENTIFY -> AVOID_OBSTACLE -> WALL_FOLLOW
// =====================================

// ---- From other modules ----
extern bool frontObstacle();        // avoidObstacle.ino
extern void startAvoidObstacle();
extern void updateAvoidObstacle();
extern bool avoidObstacleDone();
extern void startIdentify();        // identify.ino
extern bool identifyDone();
extern void wallFollow();           // wallFollow.ino
extern void driveWithCorrection();  // motors.ino

enum State { WALL_FOLLOW, IDENTIFY, AVOID_OBSTACLE };
State state = WALL_FOLLOW;   // initial state

void updateState() {
  switch (state) {

    case WALL_FOLLOW:
      if (frontObstacle()) {
        startIdentify();
        state = IDENTIFY;
        break;
      }
      wallFollow();
      driveWithCorrection();
      break;

    case IDENTIFY:
      if (identifyDone()) {
        startAvoidObstacle();
        state = AVOID_OBSTACLE;
      }
      break;

    case AVOID_OBSTACLE:
      updateAvoidObstacle();
      if (avoidObstacleDone()) {
        state = WALL_FOLLOW;
      }
      break;
  }
}

void printState() {
  Serial.print("STATE: ");
  switch (state) {
    case WALL_FOLLOW:    Serial.println("WALL-FOLLOW");    break;
    case IDENTIFY:       Serial.println("IDENTIFY");       break;
    case AVOID_OBSTACLE: Serial.println("AVOID-OBSTACLE"); break;
  }
}