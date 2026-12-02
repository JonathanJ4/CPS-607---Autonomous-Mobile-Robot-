// =====================================
// MAIN - setup everything + read sensors
// =====================================

const unsigned long IR_UPDATE_MS = 5;
unsigned long lastIrMs = 0;

void setup() {
  setupPrinting();  // starts Serial

  setupMotors();
  setupKinematics();
  setupUltrasonics();  // replaces the 3 separate ultra setups
  setupIrFront();
  setupIrBack();

  printSetupDone();
}

void loop() {
  unsigned long now = millis();

  updateUltrasonics(now);  // handles gap + whose turn it is

  if (now - lastIrMs >= IR_UPDATE_MS) {
    lastIrMs = now;
    readIrFront();
    readIrBack();
  }

  updateStateMachine();
  updatePrinting();
}