// ULTRASONIC SENSOR - FRONT

const int TRIG_FRONT_PIN = 3;
const int ECHO_FRONT_PIN = 4;

float ultraFrontCm = -1;   // latest distance in cm (-1 = no echo)

void setupUltraFront() {
  pinMode(TRIG_FRONT_PIN, OUTPUT);
  pinMode(ECHO_FRONT_PIN, INPUT);
  digitalWrite(TRIG_FRONT_PIN, LOW);
}

void readUltraFront() {
  digitalWrite(TRIG_FRONT_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_FRONT_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_FRONT_PIN, LOW);

  unsigned long us = pulseIn(ECHO_FRONT_PIN, HIGH, 12000);
  ultraFrontCm = (us == 0) ? -1 : us * 0.01715;
}

void printUltraFront() {
  Serial.print("ULTRA-FRONT: ");
  if (ultraFrontCm < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraFrontCm, 2); Serial.println(" cm"); }
}