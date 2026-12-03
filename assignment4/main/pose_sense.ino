// Updates pose.x / pose.y from the ultrasonics, using the heading to know
// which wall each sensor is looking at.
void sensePose() {
  // nearest of the 4 headings: 0..3 = east, north, west, south
  int h = ((int)((pose.theta + 45.0) / 90.0)) % 4;

  bool frontOk = ultraFrontCm > 0;
  bool rightOk = ultraRightFrontCm > 0 && ultraRightBackCm > 0;

  // front sensor
  if (frontOk) {
    float d = (ultraFrontCm + FRONT_OFFSET_CM) / 100.0;
    switch (h) {
      case 0: pose.x = ARENA_M - d; break;
      case 1: pose.y = ARENA_M - d; break;
      case 2: pose.x = d;           break;
      case 3: pose.y = d;           break;
    }
  }

  // right sensors (average of front and back)
  if (rightOk) {
    float r = ((ultraRightFrontCm + ultraRightBackCm) / 2.0 + RIGHT_OFFSET_CM) / 100.0;
    switch (h) {
      case 0: pose.y = r;           break;
      case 1: pose.x = ARENA_M - r; break;
      case 2: pose.y = ARENA_M - r; break;
      case 3: pose.x = r;           break;
    }
  }

  pose.x = constrain(pose.x, 0.0, ARENA_M);
  pose.y = constrain(pose.y, 0.0, ARENA_M);
}