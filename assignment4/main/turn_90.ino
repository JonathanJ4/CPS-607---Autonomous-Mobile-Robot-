// =====================================================================
// STATE: TURN_90
// Open-loop timed in-place turn to the LEFT (anti-clockwise), then a short
// settle so the ultrasonic filters refresh. Uses only motors.
// =====================================================================
const unsigned long T90_TURN_MS   = 450;   // CALIBRATE so it really turns 90 deg
const unsigned long T90_SETTLE_MS = 250;

unsigned long t90T0 = 0;
bool t90Stopped = false;

void turn90Enter() {
  t90T0 = millis();
  t90Stopped = false;
}

// call every loop; returns true when finished
bool turn90Update() {
  unsigned long dt = millis() - t90T0;
  if (dt < T90_TURN_MS) { turnAntiClockwise(); return false; }
  if (!t90Stopped) { stopMotors(); t90Stopped = true; }
  return dt >= T90_TURN_MS + T90_SETTLE_MS;
}