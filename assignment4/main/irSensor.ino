// =====================================
// IR MODULE (front, back)
// =====================================

// ---------- FRONT ----------
const int IR_FRONT_PIN = 8;
int irFront = 0;   // latest reading (0 or 1)

void setupIrFront() {
  pinMode(IR_FRONT_PIN, INPUT);
}

void readIrFront() {
  irFront = !digitalRead(IR_FRONT_PIN);
}

void printIrFront() {
  Serial.print("IR-FRONT: ");
  Serial.println(irFront);
}

// ---------- BACK ----------
const int IR_BACK_PIN = 7;
int irBack = 0;   // latest reading (0 or 1)

void setupIrBack() {
  pinMode(IR_BACK_PIN, INPUT);
}

void readIrBack() {
  irBack = !digitalRead(IR_BACK_PIN);
}

void printIrBack() {
  Serial.print("IR-BACK: ");
  Serial.println(irBack);
}

// ---------- SETUP + UPDATE ----------
void setupIrs() {
  setupIrFront();
  setupIrBack();
}

// Call every loop(), no timing needed
void updateIrs() {
  readIrFront();
  readIrBack();
}