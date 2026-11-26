
#include <math.h>

// =====================================
// ULTRASONIC SENSOR PINS
// =====================================
const int TRIG_FRONT = 3;
const int ECHO_FRONT = 4;

const int TRIG_RF = 2;
const int ECHO_RF = 11;

const int TRIG_RR = 12;
const int ECHO_RR = 13;

// =====================================
// IR SENSOR PINS
// =====================================
const int IR_FRONT_PIN = 8;
const int IR_RIGHT_PIN = 7;

// =====================================
// MOTOR DRIVER PINS
// =====================================
const int A_1B = 5;
const int A_1A = 6;

const int B_2A = 9;
const int B_1A = 10;

// =====================================
// MOTOR SETTINGS
// =====================================
const int FORWARD_PWM = 150;
const int TURN_PWM = 140;
const int ALIGN_PWM = 120;

const int WALL_FOLLOW_PWM = 140;
const int CORNER_APPROACH_PWM = 110;

const int RIGHT_PWM_TRIM = 10;
const int LEFT_PWM_TRIM = 0;

// =====================================
// ENVIRONMENT SETTINGS
// =====================================
const float ARENA_SIZE_CM = 150.0;

// =====================================
// DISTANCE SETTINGS
// =====================================

// First wall approach
const float STOP_DISTANCE = 25.0;

// Physical separation between right sensors
const float BASELINE_CM = 11.0;

// Desired distance from right wall
const float TARGET_WALL_DISTANCE = 15.0;

// Corner approach
const float CORNER_SLOW_DISTANCE = 30.0;
const float CORNER_STOP_DISTANCE = 12.0;

// Minimum safety distance
const float MIN_SAFE_DISTANCE = 5.0;

// Maximum valid right-wall distances
const float INITIAL_MAX_DISTANCE = 160.0;
const float FINAL_MAX_DISTANCE = 60.0;

// =====================================
// ALIGNMENT SETTINGS
// =====================================
const float WALL_DETECT_DIFF = 5.0;
const float ALIGN_TOLERANCE_CM = 1.0;

const int REQUIRED_STABLE_READINGS = 3;
const int MAX_MISSING_ECHO = 3;

// =====================================
// WALL FOLLOWING CONTROLLER
// =====================================

// Distance PI controller
const float KP_DISTANCE = 3.0;
const float KI_DISTANCE = 0.2;

// Heading P controller
const float KP_HEADING = 2.0;

// Integral windup protection
const float INTEGRAL_LIMIT = 20.0;

// Maximum steering correction
const float MAX_CORRECTION = 45.0;

float distanceIntegral = 0.0;
unsigned long previousControlTime = 0;

// =====================================
// IR SENSOR SETTINGS
// =====================================

// HIGH represents black.
// Change individually if reversed.
const bool FRONT_BLACK_IS_HIGH = true;
const bool RIGHT_BLACK_IS_HIGH = true;

const int IR_SAMPLES = 9;

// These ranges MUST be tested with actual walls.
const float FRONT_IR_MIN_CM = 5.0;
const float FRONT_IR_MAX_CM = 18.0;

const float RIGHT_IR_MIN_CM = 5.0;
const float RIGHT_IR_MAX_CM = 18.0;

const int REQUIRED_COLOR_READINGS = 3;

// =====================================
// ROBOT SENSOR OFFSETS
// =====================================

// Measure from robot's reference point
// to the face of each ultrasonic sensor.
//
// -1 means not measured yet.

const float FRONT_SENSOR_OFFSET = -1.0;
const float RIGHT_SENSOR_OFFSET = -1.0;

// =====================================
// TIMING SETTINGS
// =====================================
const unsigned long ECHO_TIMEOUT_US = 12000;

const int PING_GAP_MS = 60;

const int TURN_STEP_MS = 180;
const int ALIGN_STEP_MS = 80;
const int SETTLE_MS = 100;

const unsigned long PHASE_TIMEOUT_MS = 45000;
const unsigned long TOTAL_TIMEOUT_MS = 180000;

// =====================================
// FINITE STATE MACHINE
// =====================================
enum RobotState {
  FIND_WALL,

  INITIAL_SEARCH,
  INITIAL_ALIGN,

  TURN_LEFT,
  ALIGN_WALL,

  FOLLOW_WALL,
  CORNER_ALIGN,
  IDENTIFY_CORNER,

  LOCALIZED,
  ERROR_STOP
};

RobotState state = FIND_WALL;

// =====================================
// WALL COLOUR TYPES
// =====================================
enum WallColor {
  UNKNOWN,
  BLACK,
  WHITE
};

WallColor frontColor = UNKNOWN;
WallColor rightColor = UNKNOWN;

WallColor previousFrontColor = UNKNOWN;
WallColor previousRightColor = UNKNOWN;

// =====================================
// GLOBAL SENSOR VALUES
// =====================================
float dFront = -1;
float dRF = -1;
float dRR = -1;

float rightDistance = -1;
float headingError = 0;

// =====================================
// GLOBAL ROBOT POSE
// =====================================
float robotX = 0.0;
float robotY = 0.0;
float robotTheta = 0.0;

bool poseValid = false;

const char* identifiedCorner = "UNKNOWN";

// =====================================
// STATE VARIABLES
// =====================================
unsigned long stateStartTime = 0;
unsigned long totalStartTime = 0;

int stableReadings = 0;
int missingReadings = 0;
int stableColorReadings = 0;
int turnSteps = 0;

// =====================================
// FUNCTION DECLARATIONS
// =====================================
// No separate header file required.

void changeState(RobotState newState);

WallColor readIRColor(
  int pin,
  bool blackIsHigh,
  float distance,
  float minDistance,
  float maxDistance
);

const char* colorName(WallColor color);

// =====================================
// SETUP
// =====================================
void setup() {

  Serial.begin(115200);

  setupMotors();
  setupSensors();

  stopMotors();

  Serial.println("============================");
  Serial.println("CPS607 - Assignment 4");
  Serial.println("Wall Search and Localization");
  Serial.println("============================");

  // Time to position robot
  delay(3000);

  totalStartTime = millis();

  changeState(FIND_WALL);
}

// =====================================
// MAIN LOOP
// =====================================
void loop() {

  // Read all ultrasonic sensors
  updateSensors();

  // Display all sensor readings
  printSensorValues();

  // Safety checks
  if (state != LOCALIZED &&
      state != ERROR_STOP) {

    if (millis() - totalStartTime >=
        TOTAL_TIMEOUT_MS) {

      Serial.println("ERROR: Total timeout.");
      changeState(ERROR_STOP);
      return;
    }

    if (millis() - stateStartTime >=
        PHASE_TIMEOUT_MS) {

      Serial.println("ERROR: State timeout.");
      changeState(ERROR_STOP);
      return;
    }

    if (tooClose(dFront) ||
        tooClose(dRF) ||
        tooClose(dRR)) {

      Serial.println("ERROR: Wall too close.");
      changeState(ERROR_STOP);
      return;
    }
  }

  // Execute current state
  runStateMachine();
}