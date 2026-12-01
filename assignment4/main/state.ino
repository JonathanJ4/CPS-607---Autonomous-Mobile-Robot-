// =====================================
// STATE MACHINE - decides WHEN to switch only
// FIND_WALL -> WALL_FOLLOW -> IDENTIFY -> AVOID_OBSTACLE -> WALL_FOLLOW
// =====================================

extern bool frontObstacle();        // avoidObstacle.ino
extern void startAvoidObstacle();
extern void updateAvoidObstacle();
extern bool avoidObstacleDone();
extern void startIdentify();        // identify.ino
extern bool identifyDone();
extern bool updateFindWall();       // findWall.ino
extern const char* findPhaseName();
extern void wallFollow();           // wallFollow.ino
extern void driveWithCorrection();  // motors.ino

enum State { FIND_WALL, WALL_FOLLOW, IDENTIFY, AVOID_OBSTACLE };
State state = FIND_WALL;   // initial state

void updateState() {
  switch (state) {

    case FIND_WALL:
      if (frontObstacle()) {
        startIdentify();
        state = IDENTIFY;
        break;
      }
      if (updateFindWall()) {
        state = WALL_FOLLOW;
      }
      break;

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
    case FIND_WALL:
      Serial.print("FIND-WALL (");
      Serial.print(findPhaseName());
      Serial.println(")");
      break;
    case WALL_FOLLOW:    Serial.println("WALL-FOLLOW");    break;
    case IDENTIFY:       Serial.println("IDENTIFY");       break;
    case AVOID_OBSTACLE: Serial.println("AVOID-OBSTACLE"); break;
  }
}