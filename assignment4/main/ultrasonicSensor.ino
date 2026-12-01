// =====================================
// ULTRASONIC MODULE (front, right-front, right-back)
// =====================================

const float DISTANCE_BETWEEN_RIGHT_SENSOR = 13.5;  // cm

// 1.5 m max range: round trip 3 m / 343 m/s = ~8.75 ms, so 9000 us timeout
const unsigned long ULTRA_TIMEOUT = 9000;   // us
const unsigned long ULTRA_PING_GAP = 10;    // ms, must be longer than the timeout
const float ULTRA_MAX = 150.0;              // cm

unsigned long lastUltra = 0;   // ms
uint8_t ultraTurn = 0;

// Median of 3 (rejects single bad readings; -1 = no echo sorts lowest)
float median3(float a, float b, float c) {
  if (a > b) { float t = a; a = b; b = t; }
  if (b > c) { float t = b; b = c; c = t; }
  if (a > b) { float t = a; a = b; b = t; }
  return b;
}

// ---------- FRONT ----------
const int TRIG_FRONT_PIN = 3;
const int ECHO_FRONT_PIN = 4;
float ultraFront = -1;                    // cm, filtered (-1 = no echo)
float ultraFrontBuf[3] = {-1, -1, -1};    // cm
uint8_t ultraFrontIdx = 0;

void setupUltraFront() {
  pinMode(TRIG_FRONT_PIN, OUTPUT);
  pinMode(ECHO_FRONT_PIN, INPUT);
  digitalWrite(TRIG_FRONT_PIN, LOW);
}

void readUltraFront() {
  digitalWrite(TRIG_FRONT_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_FRONT_PIN, LOW);

  unsigned long us = pulseIn(ECHO_FRONT_PIN, HIGH, ULTRA_TIMEOUT);
  float cm = us * 0.01715;  // cm
  if (us == 0 || cm > ULTRA_MAX) cm = -1;

  ultraFrontBuf[ultraFrontIdx] = cm;
  ultraFrontIdx = (ultraFrontIdx + 1) % 3;
  ultraFront = median3(ultraFrontBuf[0], ultraFrontBuf[1], ultraFrontBuf[2]);
}

void printUltraFront() {
  Serial.print("ULTRA-FRONT: ");
  if (ultraFront < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraFront, 2); Serial.println(" cm"); }
}

// ---------- RIGHT-FRONT ----------
const int TRIG_RF_PIN = 2;
const int ECHO_RF_PIN = 11;
float ultraRightFront = -1;                   // cm, filtered (-1 = no echo)
float ultraRightFrontBuf[3] = {-1, -1, -1};   // cm
uint8_t ultraRightFrontIdx = 0;

void setupUltraRightFront() {
  pinMode(TRIG_RF_PIN, OUTPUT);
  pinMode(ECHO_RF_PIN, INPUT);
  digitalWrite(TRIG_RF_PIN, LOW);
}

void readUltraRightFront() {
  digitalWrite(TRIG_RF_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_RF_PIN, LOW);

  unsigned long us = pulseIn(ECHO_RF_PIN, HIGH, ULTRA_TIMEOUT);
  float cm = us * 0.01715;  // cm
  if (us == 0 || cm > ULTRA_MAX) cm = -1;

  ultraRightFrontBuf[ultraRightFrontIdx] = cm;
  ultraRightFrontIdx = (ultraRightFrontIdx + 1) % 3;
  ultraRightFront = median3(ultraRightFrontBuf[0], ultraRightFrontBuf[1], ultraRightFrontBuf[2]);
}

void printUltraRightFront() {
  Serial.print("ULTRA-RIGHT-FRONT: ");
  if (ultraRightFront < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraRightFront, 2); Serial.println(" cm"); }
}

// ---------- RIGHT-BACK ----------
const int TRIG_RB_PIN = 12;
const int ECHO_RB_PIN = 13;
float ultraRightBack = -1;                    // cm, filtered (-1 = no echo)
float ultraRightBackBuf[3] = {-1, -1, -1};    // cm
uint8_t ultraRightBackIdx = 0;

void setupUltraRightBack() {
  pinMode(TRIG_RB_PIN, OUTPUT);
  pinMode(ECHO_RB_PIN, INPUT);
  digitalWrite(TRIG_RB_PIN, LOW);
}

void readUltraRightBack() {
  digitalWrite(TRIG_RB_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_RB_PIN, LOW);

  unsigned long us = pulseIn(ECHO_RB_PIN, HIGH, ULTRA_TIMEOUT);
  float cm = us * 0.01715;  // cm
  if (us == 0 || cm > ULTRA_MAX) cm = -1;

  ultraRightBackBuf[ultraRightBackIdx] = cm;
  ultraRightBackIdx = (ultraRightBackIdx + 1) % 3;
  ultraRightBack = median3(ultraRightBackBuf[0], ultraRightBackBuf[1], ultraRightBackBuf[2]);
}

void printUltraRightBack() {
  Serial.print("ULTRA-RIGHT-BACK: ");
  if (ultraRightBack < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraRightBack, 2); Serial.println(" cm"); }
}

// ---------- SETUP + SCHEDULING ----------
void setupUltrasonics() {
  setupUltraFront();
  setupUltraRightFront();
  setupUltraRightBack();
}

// Call every loop(): one ping per gap, round-robin
void updateUltrasonics() {
  unsigned long now = millis();  // ms
  if (now - lastUltra < ULTRA_PING_GAP) return;
  lastUltra = now;

  switch (ultraTurn) {
    case 0: readUltraFront();      break;
    case 1: readUltraRightFront(); break;
    case 2: readUltraRightBack();  break;
  }
  ultraTurn = (ultraTurn + 1) % 3;
}

// =====================================
// PUBLIC API  (the ONLY way other files read this module)
// =====================================
float ussFront()      { return ultraFront; }        // cm, -1 = no echo
float ussRightFront() { return ultraRightFront; }   // cm, -1 = no echo
float ussRightBack()  { return ultraRightBack; }    // cm, -1 = no echo

// front distance, 999 when there is no echo
float frontDist() { return ultraFront < 0 ? 999.0 : ultraFront; }

// both right sensors have an echo within maxCm
bool rightWallValid(float maxCm) {
  return ultraRightFront >= 0 && ultraRightBack >= 0 &&
         ultraRightFront <= maxCm && ultraRightBack <= maxCm;
}

// heading error vs right wall, rad. + = nose pointing away from the wall
float rightWallAngle() {
  return atan2(ultraRightFront - ultraRightBack, DISTANCE_BETWEEN_RIGHT_SENSOR);
}

// perpendicular distance to right wall, cm
float rightWallDist() {
  return 0.5 * (ultraRightFront + ultraRightBack) * cos(rightWallAngle());
}