// IR SENSORS - BACK + FRONT

const int IR_BACK_PIN  = 7;
const int IR_FRONT_PIN = 8;

int irBack  = 0;    // latest readings (0 or 1)
int irFront = 0;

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

// NOTE: printIr() is defined in printing.ino, so don't define it here.