// =====================================
// MAIN - setup everything + read sensors
// =====================================

// ---- Timing (all millis based, no delay()) ----
const unsigned long ULTRA_PING_GAP_MS = 60;  // gap between pings (avoids crosstalk)
const unsigned long IR_UPDATE_MS = 5;

unsigned long lastUltraMs = 0;
unsigned long lastIrMs = 0;
uint8_t ultraTurn = 0;  // which ultrasonic pings next

// =====================================
// SETUP
// =====================================
void setup() {
  setupPrinting();  // starts Serial

  setupMotors();
  setupKinematics();
  setupUltraFront();
  setupUltraRightFront();
  setupUltraRightBack();
  setupIrFront();
  setupIrBack();

  printSetupDone();
}

// =====================================
// LOOP (non-blocking, millis scheduled)
// =====================================
void loop() {
  unsigned long now = millis();

  // Ultrasonics: one ping per gap, round-robin
  if (now - lastUltraMs >= ULTRA_PING_GAP_MS) {
    lastUltraMs = now;
    switch (ultraTurn) {
      case 0: readUltraFront(); break;
      case 1: readUltraRightFront(); break;
      case 2: readUltraRightBack(); break;
    }
    ultraTurn = (ultraTurn + 1) % 3;
  }

  // IR sensors
  if (now - lastIrMs >= IR_UPDATE_MS) {
    lastIrMs = now;
    readIrFront();
    readIrBack();
  }

  wallFollow();
  driveWithCorrection();
  updatePrinting();
}