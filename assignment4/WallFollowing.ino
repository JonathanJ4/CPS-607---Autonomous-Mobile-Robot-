// =====================================
// RIGHT WALL FOLLOWING CONTROLLER
// =====================================
void followRightWall() {

  // Calculate elapsed time
  unsigned long now = millis();

  float dt = 0.0;

  if (previousControlTime != 0) {

    dt = (now - previousControlTime)
         / 1000.0;
  }

  previousControlTime = now;

  // Prevent excessively large time steps
  dt = constrain(dt, 0.0f, 0.5f);

  // ===================================
  // DISTANCE ERROR
  // ===================================

  // Positive = too far from right wall
  // Negative = too close to right wall

  float distanceError =
    rightDistance - TARGET_WALL_DISTANCE;

  // ===================================
  // INTEGRAL ERROR
  // ===================================
  distanceIntegral += distanceError * dt;

  distanceIntegral = constrain(
    distanceIntegral,
    -INTEGRAL_LIMIT,
    INTEGRAL_LIMIT
  );

  // ===================================
  // PI DISTANCE CONTROL
  // ===================================
  float distanceCorrection =
      KP_DISTANCE * distanceError
    + KI_DISTANCE * distanceIntegral;

  // ===================================
  // HEADING CONTROL
  // ===================================

  // Positive heading error means
  // robot points towards the right wall

  float headingCorrection =
    KP_HEADING * headingError;

  // ===================================
  // COMBINE CORRECTIONS
  // ===================================

  // Positive correction = steer right
  // Negative correction = steer left

  float correction =
    distanceCorrection - headingCorrection;

  correction = constrain(
    correction,
    -MAX_CORRECTION,
    MAX_CORRECTION
  );

  // ===================================
  // SELECT BASE SPEED
  // ===================================
  int basePWM = WALL_FOLLOW_PWM;

  // Slow down near corner
  if (dFront <= CORNER_SLOW_DISTANCE) {

    basePWM = CORNER_APPROACH_PWM;

    Serial.println("Approaching corner...");
  }

  // ===================================
  // CALCULATE MOTOR SPEEDS
  // ===================================
  int leftPWM =
    basePWM +
    correction +
    LEFT_PWM_TRIM;

  int rightPWM =
    basePWM -
    correction +
    RIGHT_PWM_TRIM;

  leftPWM = constrain(leftPWM, 0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  // ===================================
  // MOVE ROBOT
  // ===================================
  setMotors(leftPWM, rightPWM);

  // ===================================
  // DEBUG OUTPUT
  // ===================================
  Serial.print("Distance error: ");
  Serial.print(distanceError, 2);

  Serial.print(" | Heading error: ");
  Serial.print(headingError, 2);

  Serial.print(" | Integral: ");
  Serial.print(distanceIntegral, 2);

  Serial.print(" | Correction: ");
  Serial.print(correction, 2);

  Serial.print(" | LEFT PWM: ");
  Serial.print(leftPWM);

  Serial.print(" | RIGHT PWM: ");
  Serial.println(rightPWM);
}