// =====================================
// MAIN
// =====================================

void setup() {
  setupPrinting();  
  setupMotors();
  setupUltrasonics();
  setupIrs();
}

void loop() {
  updateUltrasonics();
  updateIrs();

  updateState();
  updatePrinting();
}