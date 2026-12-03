// MOTORS

const int RIGHT_1B = 5;
const int RIGHT_1A = 6;
const int LEFT_2A = 9;
const int LEFT_1A = 10;

const int BASE_PWM = 150;
const int TURNING_PWM = 100;

const int MIN_PWM = 60;
const int MAX_PWM = 255;

const float RIGHT_BIAS = 1;
const float LEFT_BIAS = 1;

int leftPwmOut  = 0;
int rightPwmOut = 0;

// Active braking: drives both inputs of each motor HIGH for a moment (shorts the motor
// on L298N / L9110 / DRV8833 style drivers) so the robot does not coast past the waypoint.
// Enable with USE_ACTIVE_BRAKE in main.ino.
const unsigned long BRAKE_MS         = 30;

void stopMotors() {
  analogWrite(RIGHT_1A, 0);
  analogWrite(RIGHT_1B, 0);
  analogWrite(LEFT_1A, 0);
  analogWrite(LEFT_2A, 0);
  leftPwmOut  = 0;
  rightPwmOut = 0;
}

void brakeMotors() {
  analogWrite(RIGHT_1A, 255);
  analogWrite(RIGHT_1B, 255);
  analogWrite(LEFT_1A, 255);
  analogWrite(LEFT_2A, 255);
  delay(BRAKE_MS);
  stopMotors();
}

void setupMotors() {
  pinMode(RIGHT_1A, OUTPUT);
  pinMode(RIGHT_1B, OUTPUT);
  pinMode(LEFT_1A, OUTPUT);
  pinMode(LEFT_2A, OUTPUT);
  stopMotors();
}

void moveForward(int leftPwm, int rightPwm) {
  leftPwm  = constrain(leftPwm,  MIN_PWM, MAX_PWM);
  rightPwm = constrain(rightPwm, MIN_PWM, MAX_PWM);

  leftPwmOut  = leftPwm;
  rightPwmOut = rightPwm;

  analogWrite(RIGHT_1A, rightPwm);
  analogWrite(RIGHT_1B, 0);

  analogWrite(LEFT_1A, 0);
  analogWrite(LEFT_2A, leftPwm);
}

// Uses the correction value declared in main.ino
void driveWithCorrection() {
  int base = BASE_PWM * speedScale;
  moveForward((base + (int)correction) * LEFT_BIAS,
              (base - (int)correction) * RIGHT_BIAS);
}

void moveBackward(int pwm) {
  analogWrite(RIGHT_1A, 0);
  analogWrite(RIGHT_1B, pwm);
  analogWrite(LEFT_1A, pwm);
  analogWrite(LEFT_2A, 0);
}

// Spin left in place: right wheel forward, left wheel backward
void turnLeftInPlace() {
  analogWrite(RIGHT_1A, BASE_PWM);
  analogWrite(RIGHT_1B, 0);

  analogWrite(LEFT_1A, BASE_PWM);
  analogWrite(LEFT_2A, 0);

  leftPwmOut  = -BASE_PWM;
  rightPwmOut = BASE_PWM;
}

// Spin right in place
void turnRightInPlace() {
  analogWrite(RIGHT_1A, 0);
  analogWrite(RIGHT_1B, TURNING_PWM);

  analogWrite(LEFT_1A, 0);
  analogWrite(LEFT_2A, TURNING_PWM);

  leftPwmOut  = TURNING_PWM;
  rightPwmOut = -TURNING_PWM;
}