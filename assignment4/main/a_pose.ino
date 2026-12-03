// =====================================
// POSE UPDATE - keeps pose.x, pose.y, pose.theta current
// Heading index: 0 = E, 1 = N, 2 = W, 3 = S (walls are axis aligned).
//  - theta = nominal heading + small error from the 2 right ultrasonics
//  - along-track coordinate comes from the FRONT ultrasonic (when it has an echo)
//  - cross-track coordinate comes from the RIGHT ultrasonics
//  - when a sensor has no echo, dead-reckon with CRUISE_CMPS
// Call only while NOT spinning in place.
// =====================================

extern Pose  pose;
extern float ultraFrontCm, ultraRightFrontCm, ultraRightBackCm;
extern int   leftPwmOut, rightPwmOut;

static unsigned long poseLastMs = 0;

int poseHeadingIdx() {
  int idx = (int)floor(pose.theta / 90.0 + 0.5);
  return ((idx % 4) + 4) % 4;
}

void poseSetNominalIdx(int idx) {
  pose.theta = (float)(((idx % 4) + 4) % 4) * 90.0;
}

void poseUpdate(unsigned long now) {
  if (!pose.known) return;

  float dt = (poseLastMs == 0) ? 0.0 : (now - poseLastMs) / 1000.0;
  if (dt > 0.2) dt = 0.2;
  poseLastMs = now;

  int h = poseHeadingIdx();
  bool rightOk = (ultraRightFrontCm >= 0 && ultraRightBackCm >= 0);

  // heading: + = nose rotated CCW (away from the right wall)
  float hdg = 0.0;
  if (rightOk) hdg = atan2(ultraRightFrontCm - ultraRightBackCm, ULTRA_SPACING_CM) * 180.0 / PI;
  pose.theta = h * 90.0 + hdg;

  // dead reckoning while driving forward
  if (leftPwmOut > 0 && rightPwmOut > 0) {
    float v = CRUISE_CMPS / 100.0;
    pose.x += v * dt * cos(pose.theta * PI / 180.0);
    pose.y += v * dt * sin(pose.theta * PI / 180.0);
  }

  // along-track from the front wall
  if (ultraFrontCm >= 0) {
    float d = (ultraFrontCm + FRONT_OFFSET_CM) / 100.0;
    switch (h) {
      case 0: pose.x = ARENA_M - d; break;
      case 1: pose.y = ARENA_M - d; break;
      case 2: pose.x = d;           break;
      default:pose.y = d;           break;
    }
  }

  // cross-track from the right wall
  if (rightOk) {
    float r = ((ultraRightFrontCm + ultraRightBackCm) / 2.0 + RIGHT_OFFSET_CM) / 100.0;
    switch (h) {
      case 0: pose.y = r;           break;   // right wall = south
      case 1: pose.x = ARENA_M - r; break;   // right wall = east
      case 2: pose.y = ARENA_M - r; break;   // right wall = north
      default:pose.x = r;           break;   // right wall = west
    }
  }

  pose.x = constrain(pose.x, 0.0, ARENA_M);
  pose.y = constrain(pose.y, 0.0, ARENA_M);
}