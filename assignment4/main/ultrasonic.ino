// ULTRASONIC SENSORS - FRONT, RIGHT-FRONT, RIGHT-BACK
// Front is pinged every other slot, right sensors alternate.
// Median-of-3 filter per sensor that ignores no-echo readings.
//
// Speed-ups vs. the old version:
//   - 20 ms slot gap (was 25): front every 40 ms, each right sensor every 80 ms
//   - echo timeout 9.5 ms (~163 cm, the arena never needs more): a missed echo
//     blocks the loop for 9.5 ms instead of 12 ms
//   - every valid front echo bumps ultraFrontSeq / ultraFrontMs so the pose code can
//     tell fresh readings from stale ones and predict between readings

const unsigned long ULTRA_PING_GAP_MS  = 20;
const unsigned long ULTRA_TIMEOUT_US   = 9500;   // ~163 cm max range

enum UltraId : uint8_t { ULTRA_FRONT = 0, ULTRA_RIGHT_FRONT, ULTRA_RIGHT_BACK, ULTRA_COUNT };

//                                 FRONT  R-FRONT  R-BACK
const int   ULTRA_TRIG_PIN[]   = {   3,      2,      12 };
const int   ULTRA_ECHO_PIN[]   = {   4,     11,      13 };
const char* ULTRA_NAME[]       = { "ULTRA-FRONT", "ULTRA-RIGHT-FRONT", "ULTRA-RIGHT-BACK" };

const uint8_t ULTRA_SCHEDULE[] = { ULTRA_FRONT, ULTRA_RIGHT_FRONT,
                                   ULTRA_FRONT, ULTRA_RIGHT_BACK };
const uint8_t ULTRA_SCHEDULE_LEN = sizeof(ULTRA_SCHEDULE);

static unsigned long lastUltraMs = 0;
static uint8_t ultraSlot = 0;

static float   ultraHist[ULTRA_COUNT][3] = {{-1, -1, -1}, {-1, -1, -1}, {-1, -1, -1}};
static uint8_t ultraHistIdx[ULTRA_COUNT] = {0, 0, 0};

// Median of the valid (> 0) readings; -1 only if all three failed
static float median3(float a, float b, float c) {
  float v[3]; int n = 0;
  if (a > 0) v[n++] = a;
  if (b > 0) v[n++] = b;
  if (c > 0) v[n++] = c;

  if (n == 0) return -1;
  if (n == 1) return v[0];
  if (n == 2) return (v[0] + v[1]) / 2.0;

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

void updateUltrasonics(unsigned long now) {
  if (now - lastUltraMs < ULTRA_PING_GAP_MS) return;
  lastUltraMs = now;

  uint8_t id = ULTRA_SCHEDULE[ultraSlot];

  float raw = pingUltra(id);

  ultraHist[id][ultraHistIdx[id]] = raw;
  ultraHistIdx[id] = (ultraHistIdx[id] + 1) % 3;

  float cm = median3(ultraHist[id][0], ultraHist[id][1], ultraHist[id][2]);

  switch (id) {
    case ULTRA_FRONT:
      ultraFrontCm = cm;
      if (raw > 0) {            // only a real echo counts as a fresh reading
        ultraFrontSeq++;
        ultraFrontMs = now;
      }
      break;
    case ULTRA_RIGHT_FRONT: ultraRightFrontCm = cm; break;
    case ULTRA_RIGHT_BACK:  ultraRightBackCm  = cm; break;
  }

  ultraSlot = (ultraSlot + 1) % ULTRA_SCHEDULE_LEN;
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