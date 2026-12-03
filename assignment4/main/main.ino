// ===== SHARED TYPES =====
struct Pose {
  float x;
  float y;
  float theta;
  bool  known;
};

// ===== SHARED CONSTANTS (TUNE THESE) =====
const float ARENA_M          = 1.5;
const float ULTRA_SPACING_CM = 10.0;
const float CRUISE_CMPS      = 15.0;
const float FRONT_OFFSET_CM  = 5.0;
const float RIGHT_OFFSET_CM  = 5.0;

// States
const int S_IDENTIFY = 0;
const int S_TURN     = 1;
const int S_DONE     = 2;
const int S_DRIVE    = 3;
const int S_ARRIVED  = 4;

// Drive leg 0 (origin -> WP1 at 1.25, 0.25)
const float HOLD_CM       = 25.0;    // hold this far from the right wall (y = 0.25)
const float STOP_CM       = 25.0;    // stop this far from the front wall (x = 1.25)
const float KP_DIST       = 3.0;     // distance error gain (TUNE)
const float KP_HEADING    = 2.0;     // RF - RB gain, keeps the robot parallel (TUNE)
const float MAX_CORR      = 40.0;    // limit on the PWM difference
const int   HITS_NEEDED   = 3;       // consecutive front readings before stopping
const unsigned long DRIVE_TIMEOUT_MS = 15000;
const unsigned long WAIT_MS          = 3000;

// ===== SHARED VARIABLES =====
Pose  pose = {0, 0, 0, false};
int   state = S_IDENTIFY;
int   irFront = 0;
int   irBack  = 0;
float correction = 0;
unsigned long driveStart  = 0;
unsigned long arriveStart = 0;

void setup() {
  Serial.begin(115200);
  setupMotors();
  setupIrFront();
  setupIrBack();
  setupUltrasonics();
}

void loop() {
  unsigned long now = millis();

  updateUltrasonics(now);
  readIrFront();
  readIrBack();

  updateFsm(now);

  // Refresh pose from the walls, but not mid-turn (sensors aren't aligned then)
  if (pose.known && state != S_TURN) sensePose();

  debugPrint(now);
}