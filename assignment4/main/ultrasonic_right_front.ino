// ULTRASONIC SENSOR - RIGHT-FRONT

const int TRIG_RF_PIN = 2;
const int ECHO_RF_PIN = 11;

float ultraRightFrontCm = -1;   // latest distance in cm (-1 = no echo)

void setupUltraRightFront() {
  pinMode(TRIG_RF_PIN, OUTPUT);
  pinMode(ECHO_RF_PIN, INPUT);
  digitalWrite(TRIG_RF_PIN, LOW);
}

void readUltraRightFront() {
  digitalWrite(TRIG_RF_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_RF_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_RF_PIN, LOW);

  unsigned long us = pulseIn(ECHO_RF_PIN, HIGH, 12000);
  ultraRightFrontCm = (us == 0) ? -1 : us * 0.01715;
}

void printUltraRightFront() {
  Serial.print("ULTRA-RIGHT-FRONT: ");
  if (ultraRightFrontCm < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraRightFrontCm, 2); Serial.println(" cm"); }
}