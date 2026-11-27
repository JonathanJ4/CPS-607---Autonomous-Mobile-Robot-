// IR SENSOR - FRONT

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