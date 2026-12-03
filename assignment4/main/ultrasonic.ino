// =====================================
// ULTRASONIC SENSORS - FRONT, RIGHT-FRONT, RIGHT-BACK
// Module owns trig/echo and ping scheduling
// Front is pinged every other slot, right sensors alternate
// Includes a median-of-3 filter per sensor
// =====================================

const unsigned long ULTRA_PING_GAP_MS = 25;    // gap between pings (was 60)
const unsigned long ULTRA_TIMEOUT_US = 12000;  // ~85 cm max range (was 12000)

enum UltraId : uint8_t { ULTRA_FRONT = 0,
                         ULTRA_RIGHT_FRONT,
                         ULTRA_RIGHT_BACK,
                         ULTRA_COUNT };

//                                 FRONT  R-FRONT  R-BACK
const int ULTRA_TRIG_PIN[] = { 3, 2, 12 };
const int ULTRA_ECHO_PIN[] = { 4, 11, 13 };
const char* ULTRA_NAME[] = { "ULTRA-FRONT", "ULTRA-RIGHT-FRONT", "ULTRA-RIGHT-BACK" };

// Ping order: front every 2nd slot, right sensors take turns in between
const uint8_t ULTRA_SCHEDULE[] = { ULTRA_FRONT, ULTRA_RIGHT_FRONT,
                                   ULTRA_FRONT, ULTRA_RIGHT_BACK };
const uint8_t ULTRA_SCHEDULE_LEN = sizeof(ULTRA_SCHEDULE);

// Latest filtered distances in cm (-1 = no echo)
float ultraFrontCm = -1;
float ultraRightFrontCm = -1;
float ultraRightBackCm = -1;

static unsigned long lastUltraMs = 0;
static uint8_t ultraSlot = 0;  // position in ULTRA_SCHEDULE

// ---- Median filter: last 3 raw readings per sensor ----
static float ultraHist[ULTRA_COUNT][3] = { { -1, -1, -1 }, { -1, -1, -1 }, { -1, -1, -1 } };
static uint8_t ultraHistIdx[ULTRA_COUNT] = { 0, 0, 0 };
static float median3(float a, float b, float c) {
  float v[3];
  int n = 0;
  if (a > 0) v[n++] = a;
  if (b > 0) v[n++] = b;
  if (c > 0) v[n++] = c;

  if (n == 0) return -1;
  if (n == 1) return v[0];
  if (n == 2) return (v[0] + v[1]) / 2.0;

  // n == 3: normal median
  if ((v[0] >= v[1] && v[0] <= v[2]) || (v[0] <= v[1] && v[0] >= v[2])) return v[0];
  if ((v[1] >= v[0] && v[1] <= v[2]) || (v[1] <= v[0] && v[1] >= v[2])) return v[1];
  return v[2];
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

  unsigned long us = pulseIn(echo, HIGH, ULTRA_TIMEOUT_US);
  return (us == 0) ? -1 : us * 0.01715;
}

// Call every loop. Only one sensor gets trig/echo per gap.
void updateUltrasonics(unsigned long now) {
  if (now - lastUltraMs < ULTRA_PING_GAP_MS) return;
  lastUltraMs = now;

  uint8_t id = ULTRA_SCHEDULE[ultraSlot];

  // 1) raw ping
  float raw = pingUltra(id);

  // 2) store in this sensor's history
  ultraHist[id][ultraHistIdx[id]] = raw;
  ultraHistIdx[id] = (ultraHistIdx[id] + 1) % 3;

  // 3) median of the last 3
  float cm = median3(ultraHist[id][0], ultraHist[id][1], ultraHist[id][2]);

  // 4) publish
  switch (id) {
    case ULTRA_FRONT: ultraFrontCm = cm; break;
    case ULTRA_RIGHT_FRONT: ultraRightFrontCm = cm; break;
    case ULTRA_RIGHT_BACK: ultraRightBackCm = cm; break;
  }

  ultraSlot = (ultraSlot + 1) % ULTRA_SCHEDULE_LEN;
}

static void printUltraValue(const char* name, float cm) {
  Serial.print(name);
  Serial.print(": ");
  if (cm < 0) Serial.println("NO ECHO");
  else {
    Serial.print(cm, 2);
    Serial.println(" cm");
  }
}

void printUltraFront() {
  printUltraValue(ULTRA_NAME[ULTRA_FRONT], ultraFrontCm);
}
void printUltraRightFront() {
  printUltraValue(ULTRA_NAME[ULTRA_RIGHT_FRONT], ultraRightFrontCm);
}
void printUltraRightBack() {
  printUltraValue(ULTRA_NAME[ULTRA_RIGHT_BACK], ultraRightBackCm);
}