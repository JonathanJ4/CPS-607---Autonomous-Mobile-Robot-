const unsigned long BURST_MS    = 120;   // spin time per burst
const unsigned long SETTLE_MS   = 400;   // wait for fresh ultrasonic readings
const float         PARALLEL_CM = 1.0;   // |RF - RB| must be below this
const int           MIN_BURSTS  = 3;     // we start parallel too, so force some turning first

static bool          spinning;
static int           bursts;
static unsigned long phaseStart;

void startTurn90() {
  bursts = 0;
  spinning = true;
  phaseStart = millis();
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

  spinning = true;
  phaseStart = now;
  turnLeftInPlace();
  return false;
}