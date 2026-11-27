// IR SENSOR - BACK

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