// =====================================
// IR MODULE (front, right)   - the pin-7 sensor is the RIGHT one
// =====================================

// ---------- FRONT ----------
const int IR_FRONT_PIN = 8;
int irFront = 0;   // latest reading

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

// ---------- RIGHT (was called BACK) ----------
const int IR_BACK_PIN = 7;
int irBack = 0;   // latest reading

void setupIrBack() {
  pinMode(IR_BACK_PIN, INPUT);
}

void readIrBack() {
  irBack = !digitalRead(IR_BACK_PIN);
}

void printIrBack() {
  Serial.print("IR-RIGHT: ");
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

// =====================================
// PUBLIC API  (the ONLY way other files read this module)
// =====================================
const int IR_WHITE = 1;   // value the IR gives when it sees WHITE  (CALIBRATE: type "ir" in serial)

int  irFrontRaw()     { return irFront; }
int  irRightRaw()     { return irBack; }
bool irFrontIsWhite() { return irFront == IR_WHITE; }
bool irRightIsWhite() { return irBack  == IR_WHITE; }