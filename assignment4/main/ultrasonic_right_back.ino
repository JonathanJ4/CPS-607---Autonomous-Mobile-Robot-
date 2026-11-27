// ULTRASONIC SENSOR - RIGHT-BACK

const int TRIG_RB_PIN = 12;
const int ECHO_RB_PIN = 13;

float ultraRightBackCm = -1;   // latest distance in cm (-1 = no echo)

void setupUltraRightBack() {
  pinMode(TRIG_RB_PIN, OUTPUT);
  pinMode(ECHO_RB_PIN, INPUT);
  digitalWrite(TRIG_RB_PIN, LOW);
}

void readUltraRightBack() {
  digitalWrite(TRIG_RB_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_RB_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_RB_PIN, LOW);

  unsigned long us = pulseIn(ECHO_RB_PIN, HIGH, 12000);
  ultraRightBackCm = (us == 0) ? -1 : us * 0.01715;
}

void printUltraRightBack() {
  Serial.print("ULTRA-RIGHT-BACK: ");
  if (ultraRightBackCm < 0) Serial.println("NO ECHO");
  else { Serial.print(ultraRightBackCm, 2); Serial.println(" cm"); }
}