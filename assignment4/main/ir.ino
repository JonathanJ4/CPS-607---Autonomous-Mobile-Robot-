// IR SENSORS - BACK + FRONT (irFront / irBack are declared in main.ino)
// irBack is mounted on the RIGHT side (reads the right wall colour).
// With the current wiring a WHITE wall reads 1 (see identify.ino).

const int IR_BACK_PIN  = 7;
const int IR_FRONT_PIN = 8;

void setupIrFront() { pinMode(IR_FRONT_PIN, INPUT); }
void setupIrBack()  { pinMode(IR_BACK_PIN,  INPUT); }

void readIrFront() { irFront = !digitalRead(IR_FRONT_PIN); }
void readIrBack()  { irBack  = !digitalRead(IR_BACK_PIN);  }

void printIrFront() {
  Serial.print(F("IR-FRONT: "));
  Serial.println(irFront);
}

void printIrBack() {
  Serial.print(F("IR-BACK: "));
  Serial.println(irBack);
}