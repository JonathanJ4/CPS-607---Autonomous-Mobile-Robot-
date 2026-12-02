// =====================================
// POSE - where the robot is in the arena (cm) + which way it faces
// Reference frame: (0,0) bottom-left, x right (east), y up (north), arena 150 x 150
// Named a_pose so Arduino compiles it before debug.ino (tabs go alphabetically)
// =====================================

// Counter-clockwise order, so a left turn is heading + 1
enum Heading : uint8_t { HEADING_EAST = 0, HEADING_NORTH, HEADING_WEST, HEADING_SOUTH };

struct Pose {
  float   x;
  float   y;
  uint8_t heading;   // Heading enum
};

Pose pose = { -1, -1, HEADING_EAST };   // x = -1 -> not identified yet

const float ARENA_CM = 150.0;
const int   IR_WHITE = 1;   // value irFront/irBack gives on white (flip if reversed)

extern int irFront;
extern int irBack;

const char* headingName(uint8_t h) {
  switch (h) {
    case HEADING_EAST:  return "EAST";
    case HEADING_NORTH: return "NORTH";
    case HEADING_WEST:  return "WEST";
    default:            return "SOUTH";
  }
}

// Reads the two IR sensors, works out which corner we're in, and sets x, y
// and the heading the robot is facing AT THE STOP (nose into the wall).
//
//   front  back   corner        pose (cm)      facing at the stop
//   white  white  bottom-left   (0, 0)         SOUTH
//   black  white  bottom-right  (150, 0)       EAST
//   black  black  top-right     (150, 150)     NORTH
//   white  black  top-left      (0, 150)       WEST
bool identifyPose() {
  bool frontWhite = (irFront == IR_WHITE);
  bool backWhite  = (irBack  == IR_WHITE);

  if (frontWhite && backWhite) {          // white / white -> bottom-left
    pose.x = 0;         pose.y = 0;         pose.heading = HEADING_SOUTH;
  } else if (!frontWhite && !backWhite) { // black / black -> top-right
    pose.x = ARENA_CM;  pose.y = ARENA_CM;  pose.heading = HEADING_NORTH;
  } else if (frontWhite && !backWhite) {  // front white, back black -> top-left
    pose.x = 0;         pose.y = ARENA_CM;  pose.heading = HEADING_WEST;
  } else {                                // front black, back white -> bottom-right
    pose.x = ARENA_CM;  pose.y = 0;         pose.heading = HEADING_EAST;
  }
  return true;
}

// Call when a left (counter-clockwise) 90 degree turn finishes.
// An in-place turn doesn't move x/y, only the heading.
void poseTurnedLeft90() {
  pose.heading = (pose.heading + 1) % 4;
}