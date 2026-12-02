extern float ultraFrontCm;

bool turn90();  // from wallFollow.ino
void wallFollow1();
void wallFollow2();
void driveWithCorrection();
void stopMotors();

const float FRONT_TURN_CM = 15.0;  // wall follow 1 -> turn
const float FRONT_STOP_CM = 15.0;    // wall follow 2 -> stop

enum State { WALL_FOLLOW_1,
             TURN_90,
             WALL_FOLLOW_2,
             STOP };
State state = WALL_FOLLOW_1;

// something valid and close in front (-1 = no echo, so ignore it)
static bool frontBelow(float cm) {
  return ultraFrontCm > 0 && ultraFrontCm < cm;
}

void updateStateMachine() {
  switch (state) {

    case WALL_FOLLOW_1:
      wallFollow1();
      driveWithCorrection();
      if (frontBelow(FRONT_TURN_CM)) {
        stopMotors();
        delay(1000);
        state = TURN_90;
      }
      break;

    case TURN_90:
      if (turn90()) {
        state = WALL_FOLLOW_2;
        delay(1000);
        stopMotors();
      }
      break;

    case WALL_FOLLOW_2:
      wallFollow2();
      driveWithCorrection();
      if (frontBelow(FRONT_STOP_CM)) {
        stopMotors();
        state = STOP;
      }
      break;

    case STOP:
      stopMotors();
      break;
  }
}