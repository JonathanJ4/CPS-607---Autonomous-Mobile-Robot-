// =====================================
// MOTOR SETUP
// =====================================
void setupMotors() {

  pinMode(A_1A, OUTPUT);
  pinMode(A_1B, OUTPUT);

  pinMode(B_1A, OUTPUT);
  pinMode(B_2A, OUTPUT);

  stopMotors();
}

// =====================================
// CONTROL ONE MOTOR
// =====================================
void setMotor(int pinA, int pinB, int pwm) {

  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {

    analogWrite(pinB, 0);
    analogWrite(pinA, pwm);

  } else if (pwm < 0) {

    analogWrite(pinA, 0);
    analogWrite(pinB, -pwm);

  } else {

    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  }
}

// =====================================
// CONTROL BOTH MOTORS
// =====================================
void setMotors(int leftPWM, int rightPWM) {

  // Left motor: B-1A and B-2A
  setMotor(B_1A, B_2A, leftPWM);

  // Right motor: A-1A and A-1B
  setMotor(A_1A, A_1B, rightPWM);
}

// =====================================
// DRIVE STRAIGHT
// =====================================
void moveForward() {

  setMotors(
    FORWARD_PWM + LEFT_PWM_TRIM,
    FORWARD_PWM + RIGHT_PWM_TRIM
  );
}

// =====================================
// ROTATE LEFT IN PLACE
// =====================================
void rotateLeft(int pwm) {

  setMotors(-pwm, pwm);
}

// =====================================
// ROTATE RIGHT IN PLACE
// =====================================
void rotateRight(int pwm) {

  setMotors(pwm, -pwm);
}

// =====================================
// STOP MOTORS
// =====================================
void stopMotors() {

  setMotors(0, 0);
}

// =====================================
// PERFORM A ROTATION STEP
// =====================================
void turnStep(bool left, int pwm, int duration) {

  if (left) {
    rotateLeft(pwm);
  }
  else {
    rotateRight(pwm);
  }

  delay(duration);

  stopMotors();

  // Wait for robot to settle
  delay(SETTLE_MS);
}