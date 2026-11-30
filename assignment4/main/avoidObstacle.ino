// =====================================
// AVOID OBSTACLE MODULE
// Stop, then spin anticlockwise until the right side is parallel to the
// wall again. Gives up after AVOID_TIMEOUT so it never spins forever.
// =====================================

extern float ultraRightFront;   // cm
extern float ultraRightBack;    // cm
extern float ultraFront;   // cm
extern bool  identDone;  

const float FRONT_STOP_DISTANCE = 10.0;   // cm, obstacle in front triggers avoid
const float PARALLEL_TOLERANCE = 1.0;      // cm, |front - back| below this = parallel
const unsigned long AVOID_TIMEOUT = 2000;  // ms, max time spent turning

unsigned long avoidStart = 0;   // ms
bool leftParallel = false;      // turn must leave parallel before it can finish
bool avoidDone = false;


bool frontObstacle() {
  return ultraFront >= 0 && ultraFront < FRONT_STOP_DISTANCE;
}

void startAvoidObstacle() {
  stopMotors();
  identDone = false;
  avoidStart = millis();
  leftParallel = false;
  avoidDone = false;
}

bool avoidObstacleDone() {
  return avoidDone;
}

// Call every loop while in AVOID_OBSTACLE
void updateAvoidObstacle() {
  // Timeout: stop and hand back to wall follow
  if (millis() - avoidStart >= AVOID_TIMEOUT) {
    stopMotors();
    avoidDone = true;
    return;
  }

  turnAntiClockwise();

  // Don't judge parallel on bad data
  if (ultraRightFront < 0 || ultraRightBack < 0) return;

  float diff = fabs(ultraRightFront - ultraRightBack);   // cm

  if (diff >= PARALLEL_TOLERANCE) {
    leftParallel = true;
  } else if (leftParallel) {
    stopMotors();
    avoidDone = true;
  }
}