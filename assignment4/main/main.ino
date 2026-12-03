// ===== SHARED TYPES =====
struct Pose {
  float x;        // meters
  float y;        // meters
  float theta;    // degrees, 0 = east, 90 = north, 180 = west, 270 = south
  bool  known;
};

// ===== SHARED CONSTANTS (TUNE THESE) =====
const float ARENA_M         = 1.5;
const float CRUISE_CMPS     = 15.0;   // forward speed at BASE_PWM, cm/s. Only used as a prior for the
                                      // first few samples of the speed estimator (it self-calibrates).
const float FRONT_OFFSET_CM = 10.0;   // front ultrasonic face -> robot center (measured)
const float RIGHT_OFFSET_CM = 5.0;    // right ultrasonic faces -> robot centerline (measured)
const float FRONT_LAG_MS    = 40.0;   // extra age of the front reading from the median-of-3 filter
                                      // (= one front ping period = 2 x ULTRA_PING_GAP_MS)
const unsigned long WAIT_MS = 3000;   // stop time at each waypoint
const bool USE_ACTIVE_BRAKE = false;  // brake (instead of coast) at waypoints, see motors.ino. Try it, then TUNE.
float speedScale = 1.0;   // 1.0 = full speed, lowered near the end of a leg

// States
const int S_IDENTIFY = 0;
const int S_TURN     = 1;
const int S_DRIVE    = 2;
const int S_ARRIVED  = 3;
const int S_DONE     = 4;
const int S_VERIFY   = 5;
const int S_FIND_WF1  = 6;   // heading PI toward the first wall
const int S_FIND_TURN = 7;   // turn left 90 (only if the first wall was not already a corner)
const int S_FIND_WF2  = 8;   // creep into the corner (fallback)

// wallFollow() results
const int LEG_RUN    = 0;   // keep driving
const int LEG_WP_MID = 1;   // reached a waypoint in the middle of the leg
const int LEG_WP_END = 2;   // reached a waypoint at the end of the leg
const int LEG_END    = 3;   // leg finished, no waypoint here

// ===== SHARED VARIABLES =====
Pose  pose = {0, 0, 0, false};
int   state = S_FIND_WF1;   // start by finding a corner
int   irFront = 0;       // front wall IR  (reads 1 on WHITE with the current wiring, see identify.ino)
int   irBack  = 0;       // right wall IR  (same)
float correction = 0;    // wall-follow correction used by motors
unsigned long arriveStart = 0;

float ultraFrontCm      = -1;   // filtered distances in cm (-1 = no echo)
float ultraRightFrontCm = -1;
float ultraRightBackCm  = -1;
unsigned int  ultraFrontSeq = 0;   // +1 for every fresh VALID front echo (used by debounce + speed estimate)
unsigned long ultraFrontMs  = 0;   // millis() of the last valid front echo

float vFwdCmps = 0;   // estimated forward speed (cm/s), 0 when the robot is not driving

int  leg = 0;                              // current leg 0..3 = heading east, north, west, south
int  curWp = -1;                           // waypoint just reached (0..2)
bool visited[3] = {false, false, false};   // WP1, WP2, WP3

bool isTurning() {
  return state == S_TURN || state == S_FIND_TURN;
}

// true while the wheels are driving the robot forward
bool isDriving() {
  return state == S_FIND_WF1 || state == S_FIND_WF2 || state == S_DRIVE;
}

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

  // Refresh the pose BEFORE the FSM so every decision uses the newest estimate (not mid-turn)
  if (pose.known && !isTurning()) sensePose(now);

  updateFsm(now);

  debugPrint(now);
}