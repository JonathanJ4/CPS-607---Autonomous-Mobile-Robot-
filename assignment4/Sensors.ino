// =====================================
// SENSOR SETUP
// =====================================
void setupSensors() {
  pinMode(TRIG_FRONT, OUTPUT);
  pinMode(ECHO_FRONT, INPUT);

  pinMode(TRIG_RF, OUTPUT);
  pinMode(ECHO_RF, INPUT);

  pinMode(TRIG_RR, OUTPUT);
  pinMode(ECHO_RR, INPUT);

  pinMode(IR_FRONT_PIN, INPUT);
  pinMode(IR_RIGHT_PIN, INPUT);

  digitalWrite(TRIG_FRONT, LOW);
  digitalWrite(TRIG_RF, LOW);
  digitalWrite(TRIG_RR, LOW);
}

// =====================================
// READ ULTRASONIC SENSOR
// =====================================
float readDistance(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration = pulseIn(
    echo,
    HIGH,
    ECHO_TIMEOUT_US
  );

  if (duration == 0) {
    return -1;
  }

  float distance = duration * 0.0343 / 2.0;

  if (distance > 200.0) {
    return -1;
  }

  return distance;
}

// =====================================
// UPDATE ALL SENSOR VALUES
// =====================================
void updateSensors() {

  // Front ultrasonic
  dFront = readDistance(
    TRIG_FRONT,
    ECHO_FRONT
  );

  // Stop when approaching the first wall
  if (state == FIND_WALL) {
    if (dFront < 0 ||
        dFront <= STOP_DISTANCE) {
      stopMotors();
    }
  }

  // Stop when approaching a corner
  if (state == FOLLOW_WALL) {
    if (dFront < 0 ||
        dFront <= CORNER_STOP_DISTANCE) {
      stopMotors();
    }
  }

  delay(PING_GAP_MS);

  // Right-front ultrasonic
  dRF = readDistance(
    TRIG_RF,
    ECHO_RF
  );

  if (tooClose(dRF)) {
    stopMotors();
  }

  if (state == FOLLOW_WALL && dRF < 0) {
    stopMotors();
  }

  delay(PING_GAP_MS);

  // Right-rear ultrasonic
  dRR = readDistance(
    TRIG_RR,
    ECHO_RR
  );

  if (tooClose(dRR)) {
    stopMotors();
  }

  if (state == FOLLOW_WALL && dRR < 0) {
    stopMotors();
  }

  delay(PING_GAP_MS);

  // Calculate heading and right wall distance
  if (dRF >= 0 && dRR >= 0) {

    headingError = atan2(
      dRR - dRF,
      BASELINE_CM
    ) * 180.0 / PI;

    rightDistance =
      ((dRF + dRR) / 2.0) *
      cos(headingError * PI / 180.0);

  } else {

    rightDistance = -1;
    headingError = 0;
  }
}

// =====================================
// VALIDATE RIGHT WALL
// =====================================
bool validRightWall(float maxDistance) {
  return (
    dRF >= MIN_SAFE_DISTANCE &&
    dRR >= MIN_SAFE_DISTANCE &&
    dRF <= maxDistance &&
    dRR <= maxDistance
  );
}

// =====================================
// MINIMUM CLEARANCE CHECK
// =====================================
bool tooClose(float distance) {
  return (
    distance >= 0 &&
    distance < MIN_SAFE_DISTANCE
  );
}

// =====================================
// CHECK IF RIGHT WALL IS DETECTED
// =====================================
bool rightWallDetected(float maxDistance) {

  if (!validRightWall(maxDistance)) {
    return false;
  }

  return fabs(dRR - dRF) <= WALL_DETECT_DIFF;
}

// =====================================
// CHECK IF ROBOT IS PARALLEL
// =====================================
bool isParallel() {

  if (dRF < 0 || dRR < 0) {
    return false;
  }

  return fabs(dRR - dRF) <= ALIGN_TOLERANCE_CM;
}

// =====================================
// READ IR WALL COLOUR
// =====================================
WallColor readIRColor(
  int pin,
  bool blackIsHigh,
  float distance,
  float minDistance,
  float maxDistance
) {

  // Ensure the wall is within IR detection range
  if (distance < minDistance ||
      distance > maxDistance) {

    return UNKNOWN;
  }

  int highs = 0;

  // Read IR sensor multiple times
  for (int i = 0; i < IR_SAMPLES; i++) {

    if (digitalRead(pin) == HIGH) {
      highs++;
    }

    delay(2);
  }

  // Require at least 7 out of 9 matching readings
  int requiredVotes = (IR_SAMPLES * 7 + 8) / 9;

  if (highs < requiredVotes &&
      IR_SAMPLES - highs < requiredVotes) {

    return UNKNOWN;
  }

  bool high = highs > IR_SAMPLES / 2;

  bool isBlack = blackIsHigh ? high : !high;

  return isBlack ? BLACK : WHITE;
}

// =====================================
// UPDATE BOTH WALL COLOURS
// =====================================
void updateWallColors() {

  frontColor = readIRColor(
    IR_FRONT_PIN,
    FRONT_BLACK_IS_HIGH,
    dFront,
    FRONT_IR_MIN_CM,
    FRONT_IR_MAX_CM
  );

  rightColor = readIRColor(
    IR_RIGHT_PIN,
    RIGHT_BLACK_IS_HIGH,
    rightDistance,
    RIGHT_IR_MIN_CM,
    RIGHT_IR_MAX_CM
  );
}

// =====================================
// CONVERT WALL COLOUR TO TEXT
// =====================================
const char* colorName(WallColor color) {

  switch (color) {

    case BLACK:
      return "BLACK";

    case WHITE:
      return "WHITE";

    default:
      return "UNKNOWN";
  }
}

// =====================================
// PRINT INDIVIDUAL SENSOR DISTANCE
// =====================================
void printDistance(const char* label, float cm) {

  Serial.print(label);
  Serial.print(": ");

  if (cm < 0) {

    Serial.print("NO ECHO");

  } else {

    Serial.print(cm, 2);
    Serial.print(" cm");
  }

  Serial.print(" | ");
}

// =====================================
// PRINT ALL SENSOR VALUES
// =====================================
void printSensorValues() {

  printDistance("FRONT", dFront);
  printDistance("RF", dRF);
  printDistance("RR", dRR);

  if (dRF >= 0 && dRR >= 0) {

    Serial.print("Diff: ");
    Serial.print(dRR - dRF, 2);
    Serial.print(" cm | ");

    Serial.print("Angle: ");
    Serial.print(headingError, 2);
    Serial.print(" deg | ");

    printDistance("RIGHT AVG", rightDistance);
  }

  // Raw front IR reading
  Serial.print("IR-F RAW: ");
  Serial.print(digitalRead(IR_FRONT_PIN));

  // Raw right IR reading
  Serial.print(" | IR-R RAW: ");
  Serial.print(digitalRead(IR_RIGHT_PIN));

  // Current FSM state
  Serial.print(" | STATE: ");
  printState();

  Serial.println();
}