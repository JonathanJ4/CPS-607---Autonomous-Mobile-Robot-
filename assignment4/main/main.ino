// =====================================
// MAIN - setup everything + read sensors
// =====================================

void setup() {
  setupPrinting();  // starts Serial

  setupMotors();
  setupKinematics();
  setupUltrasonics();
  setupIrs();

  printSetupDone();
}

void loop() {
  updateUltrasonics();
  updateIrs();

  updateState();
  updatePrinting();
}