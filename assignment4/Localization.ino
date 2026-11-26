// =====================================
// IDENTIFY CORNER FROM WALL COLOURS
// =====================================
bool identifyCorner() {

  if (frontColor == UNKNOWN ||
      rightColor == UNKNOWN) {

    return false;
  }

  // ===================================
  // TOP-RIGHT CORNER
  // ===================================
  if (frontColor == BLACK &&
      rightColor == BLACK) {

    identifiedCorner = "TOP-RIGHT";

    robotTheta = 90.0;

    return true;
  }

  // ===================================
  // TOP-LEFT CORNER
  // ===================================
  if (frontColor == WHITE &&
      rightColor == BLACK) {

    identifiedCorner = "TOP-LEFT";

    robotTheta = 180.0;

    return true;
  }

  // ===================================
  // BOTTOM-RIGHT CORNER
  // ===================================
  if (frontColor == BLACK &&
      rightColor == WHITE) {

    identifiedCorner = "BOTTOM-RIGHT";

    robotTheta = 0.0;

    return true;
  }

  // ===================================
  // BOTTOM-LEFT CORNER
  // ===================================
  if (frontColor == WHITE &&
      rightColor == WHITE) {

    identifiedCorner = "BOTTOM-LEFT";

    robotTheta = 270.0;

    return true;
  }

  return false;
}

// =====================================
// CALCULATE GLOBAL POSITION
// =====================================
void calculateGlobalPose() {

  poseValid = false;

  // Both offsets must be measured
  if (FRONT_SENSOR_OFFSET < 0 ||
      RIGHT_SENSOR_OFFSET < 0) {

    Serial.println(
      "Sensor offsets not calibrated."
    );

    return;
  }

  if (dFront < 0 ||
      rightDistance < 0 ||
      !isParallel()) {

    Serial.println(
      "Invalid localization measurements."
    );

    return;
  }

  // Correct for sensor mounting positions
  // under the nearly axis-aligned assumption.

  float front =
    dFront + FRONT_SENSOR_OFFSET;

  float right =
    rightDistance + RIGHT_SENSOR_OFFSET;

  // ===================================
  // FACING EAST
  // ===================================
  if (robotTheta == 0.0) {

    robotX = ARENA_SIZE_CM - front;
    robotY = right;
  }

  // ===================================
  // FACING NORTH
  // ===================================
  else if (robotTheta == 90.0) {

    robotX = ARENA_SIZE_CM - right;
    robotY = ARENA_SIZE_CM - front;
  }

  // ===================================
  // FACING WEST
  // ===================================
  else if (robotTheta == 180.0) {

    robotX = front;
    robotY = ARENA_SIZE_CM - right;
  }

  // ===================================
  // FACING SOUTH
  // ===================================
  else if (robotTheta == 270.0) {

    robotX = right;
    robotY = front;
  }

  // Validate estimated coordinates
  poseValid =
    robotX >= 0 &&
    robotX <= ARENA_SIZE_CM &&
    robotY >= 0 &&
    robotY <= ARENA_SIZE_CM;
}

// =====================================
// PRINT LOCALIZATION RESULTS
// =====================================
void printLocalization() {

  Serial.println();
  Serial.println("============================");

  Serial.print("Front wall: ");
  Serial.println(colorName(frontColor));

  Serial.print("Right wall: ");
  Serial.println(colorName(rightColor));

  Serial.print("Identified corner: ");
  Serial.println(identifiedCorner);

  Serial.print("Estimated heading: ");
  Serial.print(robotTheta, 1);
  Serial.println(" degrees");

  if (poseValid) {

    Serial.print("Robot X: ");
    Serial.print(robotX, 2);
    Serial.println(" cm");

    Serial.print("Robot Y: ");
    Serial.print(robotY, 2);
    Serial.println(" cm");

    Serial.println("LOCALIZATION COMPLETE");

  } else {

    Serial.println("Corner identification complete.");

    Serial.println(
      "Global position not yet validated."
    );
  }

  Serial.println("============================");
}