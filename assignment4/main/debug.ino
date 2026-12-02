// =====================================
// PRINTING - serial commands + what gets printed
// =====================================
//
// Type a command in the Serial Monitor (115200, newline) to choose
// what gets printed:
//
//   all                  everything
//   ir                   both IR sensors
//   ir-front | ir-back
//   ultra                all 3 ultrasonics
//   ultra-front | ultra-right-front | ultra-right-back
//   wall                 wall follow P controller values
//   pwm                  left/right motor PWM
//   drive                wall + pwm together
//   pose                 robot pose (x, y, heading)
//   off                  stop printing
//
// =====================================

const unsigned long PRINT_INTERVAL_MS = 200;
unsigned long lastPrintMs = 0;

// ---- Values from wallFollow.ino ----
extern float errorDistance;
extern float errorHeading;
extern float correction;

// ---- Values from motors.ino ----
extern int leftPwmOut;
extern int rightPwmOut;

// ---- Values from pose.ino ----
extern Pose pose;
const char* headingName(uint8_t h);   // from a_pose.ino

// ---- Print selection flags ----
// All 8 bits of the uint8_t are used now. If you add more, widen to uint16_t.
enum PrintFlags : uint8_t {
  P_ULTRA_FRONT = 1 << 0,
  P_ULTRA_RF    = 1 << 1,
  P_ULTRA_RB    = 1 << 2,
  P_IR_FRONT    = 1 << 3,
  P_IR_BACK     = 1 << 4,
  P_WALL        = 1 << 5,
  P_PWM         = 1 << 6,
  P_POSE        = 1 << 7
};
const uint8_t P_ULTRA = P_ULTRA_FRONT | P_ULTRA_RF | P_ULTRA_RB;
const uint8_t P_IR    = P_IR_FRONT | P_IR_BACK;
const uint8_t P_ALL   = P_ULTRA | P_IR | P_WALL | P_PWM | P_POSE;

uint8_t printMask = P_ALL;

// ---- Serial command buffer ----
char    cmdBuf[24];
uint8_t cmdLen = 0;

void printHelp() {
  Serial.println(F("Commands: all | ir | ir-front | ir-back | ultra | "
                   "ultra-front | ultra-right-front | ultra-right-back | "
                   "wall | pwm | drive | pose | off"));
}

void handleCommand(const char *c) {
  if      (!strcmp(c, "all"))               printMask = P_ALL;
  else if (!strcmp(c, "ir"))                printMask = P_IR;
  else if (!strcmp(c, "ir-front"))          printMask = P_IR_FRONT;
  else if (!strcmp(c, "ir-back"))           printMask = P_IR_BACK;
  else if (!strcmp(c, "ultra"))             printMask = P_ULTRA;
  else if (!strcmp(c, "ultra-front"))       printMask = P_ULTRA_FRONT;
  else if (!strcmp(c, "ultra-right-front")) printMask = P_ULTRA_RF;
  else if (!strcmp(c, "ultra-right-back"))  printMask = P_ULTRA_RB;
  else if (!strcmp(c, "wall"))              printMask = P_WALL;
  else if (!strcmp(c, "pwm"))               printMask = P_PWM;
  else if (!strcmp(c, "drive"))             printMask = P_WALL | P_PWM;
  else if (!strcmp(c, "pose"))              printMask = P_POSE;
  else if (!strcmp(c, "off"))               printMask = 0;
  else { Serial.println(F("Unknown command.")); printHelp(); }
}

void readSerialCommands() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = tolower(ch);
    }
  }
}

// ---- Wall follow print ----
void printWall() {
  Serial.print(F("Distance Error: ")); Serial.println(errorDistance);
  Serial.print(F("Heading Error: "));  Serial.println(errorHeading);
  Serial.print(F("Correction: "));     Serial.println(correction);
}

// ---- Motor PWM print ----
void printPwm() {
  Serial.print(F("PWM Left: "));  Serial.println(leftPwmOut);
  Serial.print(F("PWM Right: ")); Serial.println(rightPwmOut);
}

// ---- Pose print ----
void printPose() {
  if (pose.x < 0) {
    Serial.println(F("Pose: not identified yet"));
  } else {
    Serial.print(F("Pose X: "));       Serial.print(pose.x); Serial.println(F(" cm"));
    Serial.print(F("Pose Y: "));       Serial.print(pose.y); Serial.println(F(" cm"));
    Serial.print(F("Pose Heading: ")); Serial.println(headingName(pose.heading));
  }
}

// ---- Group print helpers ----
// (printUltraFront, printIrFront, etc. are defined in your other files)
void printUltra() { printUltraFront(); printUltraRightFront(); printUltraRightBack(); }
void printIr()    { printIrFront();    printIrBack(); }

void printSelected() {
  if (printMask & P_ULTRA_FRONT) printUltraFront();
  if (printMask & P_ULTRA_RF)    printUltraRightFront();
  if (printMask & P_ULTRA_RB)    printUltraRightBack();
  if (printMask & P_IR_FRONT)    printIrFront();
  if (printMask & P_IR_BACK)     printIrBack();
  if (printMask & P_WALL)        printWall();
  if (printMask & P_PWM)         printPwm();
  if (printMask & P_POSE)        printPose();
  if (printMask) Serial.println(F("----"));
}

// ---- Called from main ----
void setupPrinting() {
  Serial.begin(115200);
}

void printSetupDone() {
  Serial.println(F("Setup complete."));
  printHelp();
}

// Call every loop: reads commands, prints on a millis timer
void updatePrinting() {
  readSerialCommands();

  unsigned long now = millis();
  if (now - lastPrintMs >= PRINT_INTERVAL_MS) {
    lastPrintMs = now;
    printSelected();
  }
}