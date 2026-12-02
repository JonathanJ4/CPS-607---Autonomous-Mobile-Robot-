extern float ultraFrontCm;

bool turn90();  // from wallFollow.ino
void wallFollow1();
void wallFollow2();
void driveWithCorrection();
void stopMotors();
bool identifyPose();        // from a_pose.ino
void poseTurnedLeft90();    // from a_pose.ino

const float FRONT_TURN_CM = 15.0;  // wall follow 1 -> turn
const float FRONT_STOP_CM = 15.0;  // wall follow 2 -> identify

const unsigned long IDENTIFY_SETTLE_MS = 300;   // let the robot settle before reading IR

enum State { WALL_FOLLOW_1,
             TURN_90,
             WALL_FOLLOW_2,
             IDENTIFY,
             TURN_AFTER_IDENTIFY,
             STOP };
State state = WALL_FOLLOW_1;

// something valid and close in front (-1 = no echo, so ignore it)
static bool frontBelow(float cm) {
  return ultraFrontCm > 0 && ultraFrontCm < cm;
}

void updateStateMachine() {
  static unsigned long identifyStartMs = 0;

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
        identifyStartMs = millis();
        state = IDENTIFY;
      }
      break;

    case IDENTIFY:
      stopMotors();
      if (millis() - identifyStartMs >= IDENTIFY_SETTLE_MS) {
        identifyPose();   // sets x, y and the heading at the stop
        state = TURN_AFTER_IDENTIFY;
      }
      break;

    case TURN_AFTER_IDENTIFY:
      // same burst turn as TURN_90: ends when the right sensors are parallel to the new wall
      if (turn90()) {
        stopMotors();
        poseTurnedLeft90();   // heading rotates 90 deg CCW
        state = STOP;
      }
      break;

    case STOP:
      stopMotors();
      break;
  }
}