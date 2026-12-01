// =====================================
// FIND WALL MODULE
// 1. SEARCH:   drive straight until a right sensor sees something
// 2. ALIGN:    spin clockwise until the nose points at it (back - front = FIND_TILT)
// 3. APPROACH: drive straight until right front reaches DISTANCE_THRESHOLD
// Then state.ino hands over to wall follow.
// =====================================

extern float ultraRightFront;               // cm
extern float ultraRightBack;                // cm
extern const float DISTANCE_BETWEEN_RIGHT_SENSOR;   // cm
extern const float DISTANCE_THRESHOLD;      // cm, from wallFollow.ino

enum FindPhase { FIND_SEARCH, FIND_ALIGN, FIND_APPROACH };
FindPhase findPhase = FIND_SEARCH;

// back - front difference to aim for. atan2(10, 13.5) = ~36.5 deg toward the wall
const float FIND_TILT = 30.0;   // cm
const int FIND_SPEED = 100;     // PWM, search and approach speed

float findAngle = 0;            // deg, current angle toward the wall (for printing)

void startFindWall() {
  findPhase = FIND_SEARCH;
}

// Call every loop while in FIND_WALL. Returns true when finished.
bool updateFindWall() {
  bool frontValid = ultraRightFront >= 0;
  bool backValid  = ultraRightBack  >= 0;

  switch (findPhase) {

    case FIND_SEARCH:
      if (frontValid || backValid) {
        stopMotors();
        findPhase = FIND_ALIGN;
      } else {
        moveForward(FIND_SPEED, FIND_SPEED);
      }
      break;

    case FIND_ALIGN:
      if (frontValid && backValid) {
        float tilt = ultraRightBack - ultraRightFront;   // cm, positive = nose toward wall
        findAngle = atan2(tilt, DISTANCE_BETWEEN_RIGHT_SENSOR) * 180.0 / PI;   // deg

        if (tilt >= FIND_TILT) {
          stopMotors();
          findPhase = FIND_APPROACH;
          break;
        }
      }
      turnClockwise();   // keep turning on bad readings too
      break;

    case FIND_APPROACH:
      if (frontValid && ultraRightFront <= DISTANCE_THRESHOLD) {
        stopMotors();
        findPhase = FIND_SEARCH;   // reset for next time
        return true;
      }
      moveForward(FIND_SPEED, FIND_SPEED);
      break;
  }
  return false;
}

const char* findPhaseName() {
  switch (findPhase) {
    case FIND_SEARCH:   return "SEARCH";
    case FIND_ALIGN:    return "ALIGN";
    default:            return "APPROACH";
  }
}