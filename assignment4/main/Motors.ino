// MOTORS

const int RIGHT_1B = 5;
const int RIGHT_1A = 6;
const int LEFT_2A = 9;
const int LEFT_1A = 10;

// Base forward speed (0-255)
const int BASE_PWM = 150;
const int TURN_PWM = 150;   // 0-255, in-place turn speed


// Limits so a wheel never stalls in the motor dead zone or exceeds max
const int MIN_PWM = 60;
const int MAX_PWM = 255;

const float RIGHT_BIAS = 1;
const float LEFT_BIAS = 1;


// Last PWM values sent to the motors (read by the printing code)
int leftPwmOut  = 0;
int rightPwmOut = 0;

void stopMotors() {
  analogWrite(RIGHT_1A, 0);
  analogWrite(RIGHT_1B, 0);
  analogWrite(LEFT_1A, 0);
  analogWrite(LEFT_2A, 0);
  leftPwmOut  = 0;
  rightPwmOut = 0;
}

void setupMotors() {
  pinMode(RIGHT_1A, OUTPUT);
  pinMode(RIGHT_1B, OUTPUT);
  pinMode(LEFT_1A, OUTPUT);
  pinMode(LEFT_2A, OUTPUT);
  stopMotors();
}

// Left wheel = motor A, right wheel = motor B
// Each PWM is 0-255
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

// Uses the wall follow correction (from wallFollow.ino)
extern float correction;

void driveWithCorrection() {
  moveForward((BASE_PWM + (int)correction) * LEFT_BIAS,
              (BASE_PWM - (int)correction) * RIGHT_BIAS);
}

void turnAntiClockwise() {
  // Right wheel forward
  analogWrite(RIGHT_1A, TURN_PWM);
  analogWrite(RIGHT_1B, 0);

  // Left wheel backward (opposite pins to moveForward)
  analogWrite(LEFT_1A, TURN_PWM);
  analogWrite(LEFT_2A, 0);

  leftPwmOut  = -TURN_PWM;   // negative = reversed, shows up in the print
  rightPwmOut = TURN_PWM;
}

// Spin in place clockwise: left wheel forward, right wheel backward
void turnClockwise() {
  analogWrite(LEFT_2A, TURN_PWM);
  analogWrite(LEFT_1A, 0);

  analogWrite(RIGHT_1B, TURN_PWM);
  analogWrite(RIGHT_1A, 0);

  leftPwmOut  = TURN_PWM;
  rightPwmOut = -TURN_PWM;
}