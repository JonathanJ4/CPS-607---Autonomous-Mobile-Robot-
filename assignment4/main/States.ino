// =====================================
// PRINT CURRENT STATE
// =====================================
void printState() {

  switch (state) {

    case FIND_WALL:
      Serial.print("FIND_WALL");
      break;

    case INITIAL_SEARCH:
      Serial.print("INITIAL_SEARCH");
      break;

    case INITIAL_ALIGN:
      Serial.print("INITIAL_ALIGN");
      break;

    case TURN_LEFT:
      Serial.print("TURN_LEFT");
      break;

    case ALIGN_WALL:
      Serial.print("ALIGN_WALL");
      break;

    case FOLLOW_WALL:
      Serial.print("FOLLOW_WALL");
      break;

    case CORNER_ALIGN:
      Serial.print("CORNER_ALIGN");
      break;

    case IDENTIFY_CORNER:
      Serial.print("IDENTIFY_CORNER");
      break;

    case LOCALIZED:
      Serial.print("LOCALIZED");
      break;

    case ERROR_STOP:
      Serial.print("ERROR_STOP");
      break;
  }
}

// =====================================
// CHANGE FSM STATE
// =====================================
void changeState(RobotState newState) {

  stopMotors();

  state = newState;
  stateStartTime = millis();

  stableReadings = 0;
  missingReadings = 0;
  stableColorReadings = 0;
  turnSteps = 0;

  previousFrontColor = UNKNOWN;
  previousRightColor = UNKNOWN;

  distanceIntegral = 0.0;
  previousControlTime = 0;

  Serial.print("NEW STATE: ");
  printState();
  Serial.println();
}

// =====================================
// COMMON ALIGNMENT FUNCTION
// =====================================
void performAlignment() {

  float difference = dRR - dRF;

  if (difference > 0) {

    Serial.println("Adjusting LEFT");

    turnStep(
      true,
      ALIGN_PWM,
      ALIGN_STEP_MS
    );

  } else {

    Serial.println("Adjusting RIGHT");

    turnStep(
      false,
      ALIGN_PWM,
      ALIGN_STEP_MS
    );
  }
}

// =====================================
// MAIN STATE MACHINE
// =====================================
void runStateMachine() {

  switch (state) {

    // =================================
    // STATE 1: FIND FRONT WALL
    // =================================
    case FIND_WALL: {

      if (dFront < 0) {

        stopMotors();

        missingReadings++;

        Serial.print("Missing front echo: ");
        Serial.println(missingReadings);

        if (missingReadings >= MAX_MISSING_ECHO) {

          changeState(INITIAL_SEARCH);
        }

        break;
      }

      missingReadings = 0;

      if (dFront <= STOP_DISTANCE) {

        stopMotors();

        Serial.println("Front wall reached.");

        delay(SETTLE_MS);

        changeState(TURN_LEFT);

      } else {

        moveForward();
      }

      break;
    }

    // =================================
    // STATE 2: INITIAL WALL SEARCH
    // =================================
    case INITIAL_SEARCH: {

      // Front echo recovered
      if (dFront >= 0) {

        Serial.println("Front echo recovered.");

        changeState(FIND_WALL);

        break;
      }

      // Check right wall
      if (rightWallDetected(
            INITIAL_MAX_DISTANCE
          )) {

        changeState(INITIAL_ALIGN);

        break;
      }

      Serial.println("Searching LEFT...");

      turnStep(
        true,
        TURN_PWM,
        TURN_STEP_MS
      );

      break;
    }

    // =================================
    // STATE 3: INITIAL ALIGNMENT
    // =================================
    case INITIAL_ALIGN: {

      if (!validRightWall(
            INITIAL_MAX_DISTANCE
          )) {

        stopMotors();

        stableReadings = 0;
        missingReadings++;

        if (missingReadings >= MAX_MISSING_ECHO) {

          changeState(INITIAL_SEARCH);
        }

        break;
      }

      missingReadings = 0;

      if (isParallel()) {

        stopMotors();

        stableReadings++;

        if (stableReadings >=
            REQUIRED_STABLE_READINGS) {

          if (dFront >= 0) {

            Serial.println(
              "Initial alignment complete."
            );

            changeState(FIND_WALL);

          } else {

            // Parallel but front echo still missing
            changeState(INITIAL_SEARCH);

            turnStep(
              true,
              TURN_PWM,
              TURN_STEP_MS
            );
          }
        }

      } else {

        stableReadings = 0;

        performAlignment();
      }

      break;
    }

    // =================================
    // STATE 4: TURN LEFT AT FRONT WALL
    // =================================
    case TURN_LEFT: {

      // Require at least one turn so that
      // we don't accept the old right wall
      // without rotating.

      if (turnSteps > 0 &&
          rightWallDetected(
            FINAL_MAX_DISTANCE
          ) &&
          (dFront > STOP_DISTANCE ||
           dFront < 0)) {

        Serial.println("Right wall detected.");

        changeState(ALIGN_WALL);

        break;
      }

      Serial.println("Turning LEFT...");

      turnStep(
        true,
        TURN_PWM,
        TURN_STEP_MS
      );

      turnSteps++;

      break;
    }

    // =================================
    // STATE 5: FINE ALIGNMENT
    // =================================
    case ALIGN_WALL: {

      if (!validRightWall(
            FINAL_MAX_DISTANCE
          )) {

        stopMotors();

        stableReadings = 0;
        missingReadings++;

        Serial.println(
          "Invalid right readings. Retrying."
        );

        if (missingReadings >= 5) {

          Serial.println("ERROR: Right wall lost.");

          changeState(ERROR_STOP);
        }

        break;
      }

      missingReadings = 0;

      if (isParallel()) {

        stopMotors();

        stableReadings++;

        Serial.print("Alignment: ");
        Serial.print(stableReadings);
        Serial.print("/");
        Serial.println(REQUIRED_STABLE_READINGS);

        if (stableReadings >=
            REQUIRED_STABLE_READINGS) {

          Serial.println("Robot is parallel.");

          // Continue to wall following
          changeState(FOLLOW_WALL);
        }

      } else {

        stableReadings = 0;

        performAlignment();
      }

      break;
    }

    // =================================
    // STATE 6: FOLLOW RIGHT WALL
    // =================================
    case FOLLOW_WALL: {

      // Stop if front reading is missing
      if (dFront < 0) {

        stopMotors();

        missingReadings++;

        distanceIntegral = 0;
        previousControlTime = 0;

        Serial.println("Waiting for front echo.");

        if (missingReadings >= 5) {

          changeState(ERROR_STOP);
        }

        break;
      }

      // Validate both right sensors
      if (!validRightWall(
            FINAL_MAX_DISTANCE
          )) {

        stopMotors();

        missingReadings++;

        distanceIntegral = 0;
        previousControlTime = 0;

        Serial.println("Right wall reading lost.");

        if (missingReadings >= 5) {

          changeState(ERROR_STOP);
        }

        break;
      }

      missingReadings = 0;

      // Front wall indicates a corner
      if (dFront <= CORNER_STOP_DISTANCE) {

        stopMotors();

        Serial.println("Corner detected!");

        delay(SETTLE_MS);

        changeState(CORNER_ALIGN);

        break;
      }

      // Continue using PI controller
      followRightWall();

      break;
    }

    // =================================
    // STATE 7: ALIGN AT CORNER
    // =================================
    case CORNER_ALIGN: {

      stopMotors();

      if (!validRightWall(
            FINAL_MAX_DISTANCE
          ) || dFront < 0) {

        missingReadings++;
        stableReadings = 0;

        if (missingReadings >= 5) {

          changeState(ERROR_STOP);
        }

        break;
      }

      missingReadings = 0;

      if (isParallel()) {

        stableReadings++;

        Serial.print("Corner alignment: ");
        Serial.println(stableReadings);

        if (stableReadings >=
            REQUIRED_STABLE_READINGS) {

          changeState(IDENTIFY_CORNER);
        }

      } else {

        stableReadings = 0;

        performAlignment();
      }

      break;
    }

    // =================================
    // STATE 8: IDENTIFY WALL COLOURS
    // =================================
    case IDENTIFY_CORNER: {

      stopMotors();

      updateWallColors();

      Serial.print("FRONT WALL: ");
      Serial.print(colorName(frontColor));

      Serial.print(" | RIGHT WALL: ");
      Serial.println(colorName(rightColor));

      if (frontColor == UNKNOWN ||
          rightColor == UNKNOWN) {

        stableColorReadings = 0;

        Serial.println(
          "Cannot classify both walls reliably."
        );

        break;
      }

      // Confirm consecutive colour readings
      if (frontColor == previousFrontColor &&
          rightColor == previousRightColor) {

        stableColorReadings++;

      } else {

        stableColorReadings = 1;
      }

      previousFrontColor = frontColor;
      previousRightColor = rightColor;

      Serial.print("Stable colour readings: ");
      Serial.println(stableColorReadings);

      if (stableColorReadings >=
          REQUIRED_COLOR_READINGS) {

        if (identifyCorner()) {

          calculateGlobalPose();

          printLocalization();

          changeState(LOCALIZED);
        }
      }

      break;
    }

    // =================================
    // STATE 9: LOCALIZATION FINISHED
    // =================================
    case LOCALIZED: {

      stopMotors();

      printLocalization();

      delay(300);

      break;
    }

    // =================================
    // SAFETY STOP
    // =================================
    case ERROR_STOP: {

      stopMotors();

      // Sensor readings continue printing
      break;
    }
  }
}