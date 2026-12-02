// =====================================
// ULTRASONIC SENSORS - FRONT, RIGHT-FRONT, RIGHT-BACK
// Module owns trig/echo and round-robin turn taking
// Includes a median-of-3 filter per sensor
// =====================================

const unsigned long ULTRA_PING_GAP_MS = 60;  // gap between pings (avoids crosstalk)

enum UltraId : uint8_t { ULTRA_FRONT = 0, ULTRA_RIGHT_FRONT, ULTRA_RIGHT_BACK, ULTRA_COUNT };

//                                 FRONT  R-FRONT  R-BACK
const int   ULTRA_TRIG_PIN[]   = {   3,      2,      12 };
const int   ULTRA_ECHO_PIN[]   = {   4,     11,      13 };
const char* ULTRA_NAME[]       = { "ULTRA-FRONT", "ULTRA-RIGHT-FRONT", "ULTRA-RIGHT-BACK" };

// Latest filtered distances in cm (-1 = no echo)
float ultraFrontCm      = -1;
float ultraRightFrontCm = -1;
float ultraRightBackCm  = -1;

static unsigned long lastUltraMs = 0;
static uint8_t ultraTurn = ULTRA_FRONT;   // whose turn to trig/echo

// ---- Median filter: last 3 raw readings per sensor ----
static float   ultraHist[ULTRA_COUNT][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};
static uint8_t ultraHistIdx[ULTRA_COUNT] = {0, 0, 0};

static float median3(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

void setupUltrasonics() {
  for (uint8_t i = 0; i < ULTRA_COUNT; i++) {
    pinMode(ULTRA_TRIG_PIN[i], OUTPUT);
    pinMode(ULTRA_ECHO_PIN[i], INPUT);
    digitalWrite(ULTRA_TRIG_PIN[i], LOW);
  }
}

// Fire one sensor and return raw distance in cm (-1 = no echo)
static float pingUltra(uint8_t id) {
  int trig = ULTRA_TRIG_PIN[id];
  int echo = ULTRA_ECHO_PIN[id];

  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long us = pulseIn(echo, HIGH, 12000);
  return (us == 0) ? -1 : us * 0.01715;
}

// Call every loop. Only one sensor gets trig/echo per gap.
void updateUltrasonics(unsigned long now) {
  if (now - lastUltraMs < ULTRA_PING_GAP_MS) return;
  lastUltraMs = now;

  // 1) raw ping
  float raw = pingUltra(ultraTurn);

  // 2) store in this sensor's history
  ultraHist[ultraTurn][ultraHistIdx[ultraTurn]] = raw;
  ultraHistIdx[ultraTurn] = (ultraHistIdx[ultraTurn] + 1) % 3;

  // 3) median of the last 3
  float cm = median3(ultraHist[ultraTurn][0],
                     ultraHist[ultraTurn][1],
                     ultraHist[ultraTurn][2]);

  // 4) publish
  switch (ultraTurn) {
    case ULTRA_FRONT:       ultraFrontCm      = cm; break;
    case ULTRA_RIGHT_FRONT: ultraRightFrontCm = cm; break;
    case ULTRA_RIGHT_BACK:  ultraRightBackCm  = cm; break;
  }

  ultraTurn = (ultraTurn + 1) % ULTRA_COUNT;
}

static void printUltraValue(const char* name, float cm) {
  Serial.print(name);
  Serial.print(": ");
  if (cm < 0) Serial.println("NO ECHO");
  else { Serial.print(cm, 2); Serial.println(" cm"); }
}

void printUltraFront()      { printUltraValue(ULTRA_NAME[ULTRA_FRONT],       ultraFrontCm); }
void printUltraRightFront() { printUltraValue(ULTRA_NAME[ULTRA_RIGHT_FRONT], ultraRightFrontCm); }
void printUltraRightBack()  { printUltraValue(ULTRA_NAME[ULTRA_RIGHT_BACK],  ultraRightBackCm); }