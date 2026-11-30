// =====================================
// IDENTIFY MODULE
// Stops, reads both IR sensors, and reports black / white.
// irFront / irBack: 1 = on = white, 0 = off = black
// =====================================

extern int irFront;   // from ir.ino
extern int irBack;    // from ir.ino

const float IDENT_WHITE = 0.0;
const float IDENT_BLACK = 1.5;

float identFront = 0;
float identBack  = 0;
const char* identLabel = "NONE";
bool identDone = false;

bool identifyDone() {
  return identDone;
}

void startIdentify() {
  stopMotors();

  identFront = irFront ? IDENT_WHITE : IDENT_BLACK;
  identBack  = irBack  ? IDENT_WHITE : IDENT_BLACK;

  if (irFront && irBack)       identLabel = "WHITE";
  else if (!irFront && !irBack) identLabel = "BLACK";
  else if (!irFront && irBack)  identLabel = "FRONT BLACK, BACK WHITE";
  else                          identLabel = "FRONT WHITE, BACK BLACK";

  printIdentify();
  identDone = true;
}

void printIdentify() {
  Serial.print("IDENTIFY: ");
  Serial.print(identLabel);
  Serial.print(" (");
  Serial.print(identFront, 1);
  Serial.print(", ");
  Serial.print(identBack, 1);
  Serial.println(")");
}