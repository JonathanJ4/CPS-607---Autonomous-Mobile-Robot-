const unsigned long BURST_MS    = 120;   // spin time per burst
const unsigned long SETTLE_MS   = 300;   // wait for fresh readings (right sensors update every ~80 ms, median of 3)
const unsigned long TURN_TIMEOUT_MS = 6000;  // give up waiting for "parallel" after this
const float         PARALLEL_CM = 1.0;   // |RF - RB| must be below this
const int           MIN_BURSTS  = 3;     // we start parallel too, so force some turning first

static bool          spinning;
static int           bursts;
static unsigned long phaseStart;
static unsigned long turnStart;

void startTurn90() {
  bursts = 0;
  spinning = true;
  phaseStart = millis();
  turnStart = phaseStart;
  turnLeftInPlace();
}

// Returns true when the turn is done
bool updateTurn90(unsigned long now) {
  if (spinning) {
    if (now - phaseStart >= BURST_MS) {
      stopMotors();
      spinning = false;
      phaseStart = now;
      bursts++;
    }
    return false;
  }

  // settling
  if (now - phaseStart < SETTLE_MS) return false;

  bool valid = ultraRightFrontCm > 0 && ultraRightBackCm > 0;
  if (bursts >= MIN_BURSTS && valid &&
      fabs(ultraRightFrontCm - ultraRightBackCm) < PARALLEL_CM) {
    return true;
  }
  if (bursts >= MIN_BURSTS && now - turnStart > TURN_TIMEOUT_MS) return true;   // never spin forever

  spinning = true;
  phaseStart = now;
  turnLeftInPlace();
  return false;
}