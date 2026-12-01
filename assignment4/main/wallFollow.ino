extern float ultraRightFront;   // cm, from ultrasonic module
extern float ultraRightBack;    // cm, from ultrasonic module

const float DISTANCE_THRESHOLD = 20.0;   // cm, target distance from wall
const float K_PD = 2.5;
const float K_PH = 2.5;

// Read by the printing code
float errorDistance = 0;   // cm
float errorHeading  = 0;   // cm, front minus back
float correction    = 0;

void wallFollow() {
  // -1 = no echo, so don't steer on bad data
  if (ultraRightFront < 0 || ultraRightBack < 0) {
    errorDistance = 0;
    errorHeading  = 0;
    correction    = 0;
    return;
  }

  float d_avg = (ultraRightFront + ultraRightBack) / 2.0;   // cm

  errorDistance = d_avg - DISTANCE_THRESHOLD;
  errorHeading  = ultraRightFront - ultraRightBack;

  correction = K_PD * errorDistance + K_PH * errorHeading;
}