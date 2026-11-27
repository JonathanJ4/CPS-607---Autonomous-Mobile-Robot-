extern float ultraRightFrontCm;
extern float ultraRightBackCm;

const float DISTANCE_THRESHOLD = 10.0;
const float K_PD = 2.5;
const float K_PH = 2.5;Z

// Read by the printing code
float errorDistance = 0;
float errorHeading  = 0;
float correction    = 0;

void wallFollow() {
  float d_avg = (ultraRightFrontCm + ultraRightBackCm) / 2.0;

  errorDistance = d_avg - DISTANCE_THRESHOLD;
  errorHeading  = ultraRightFrontCm - ultraRightBackCm;

  correction = K_PD * errorDistance + K_PH * errorHeading;
}