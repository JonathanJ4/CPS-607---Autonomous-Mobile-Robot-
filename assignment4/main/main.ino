// =====================================================================
// MAIN  (folder must be named "main")
// setup/loop + serial debug console (115200 baud, Newline).
//   help | ir | uss | state | all
//   stream <ir|uss|state|all|off>
//   go | stop | resume
//   single <on|off>            run one state at a time
//   goto <a1|t90|a2|id|idle>   jump to a state
// Other modules are only reached through their functions.
// =====================================================================
const unsigned long AUTO_START_MS = 3000;   // start this long after boot; 0 = wait for "go"

bool started = false, halted = false;
bool sIr = false, sUss = false, sState = false;
char lineBuf[32];
uint8_t lineLen = 0;
unsigned long lastStream = 0;

void printIr() {
  Serial.print(F("IR  front="));  Serial.print(irFrontRaw());
  Serial.print(irFrontIsWhite() ? F(" (WHITE)") : F(" (BLACK/none)"));
  Serial.print(F("  right="));    Serial.print(irRightRaw());
  Serial.println(irRightIsWhite() ? F(" (WHITE)") : F(" (BLACK/none)"));
}

void printUss() {
  Serial.print(F("USS front="));  Serial.print(ussFront());
  Serial.print(F("  rf="));       Serial.print(ussRightFront());
  Serial.print(F("  rb="));       Serial.print(ussRightBack());
  if (rightWallValid(150.0)) {
    Serial.print(F("  | rightDist="));  Serial.print(rightWallDist());
    Serial.print(F("cm headErr="));     Serial.print(rightWallAngle() * 180.0 / PI);
    Serial.println(F("deg"));
  } else Serial.println(F("  | right wall invalid"));
}

void printState() {
  Serial.print(F("STATE ")); Serial.print(fsmStateName());
  Serial.print(F("  single=")); Serial.println(fsmIsSingle());
}

void handleCommand(char *line) {
  char *cmd = strtok(line, " ");
  char *a1  = strtok(NULL, " ");
  if (!cmd) return;

  if      (!strcmp(cmd, "help"))  Serial.println(F("ir uss state all | stream <ir|uss|state|all|off> | go stop resume | single <on|off> | goto <a1|t90|a2|id|idle>"));
  else if (!strcmp(cmd, "ir"))    printIr();
  else if (!strcmp(cmd, "uss"))   printUss();
  else if (!strcmp(cmd, "state")) printState();
  else if (!strcmp(cmd, "all"))   { printState(); printIr(); printUss(); }
  else if (!strcmp(cmd, "stream")) {
    sIr = sUss = sState = false;
    if (a1) {
      if      (!strcmp(a1, "ir"))    sIr = true;
      else if (!strcmp(a1, "uss"))   sUss = true;
      else if (!strcmp(a1, "state")) sState = true;
      else if (!strcmp(a1, "all"))   sIr = sUss = sState = true;
    }
  }
  else if (!strcmp(cmd, "go"))     { started = true; halted = false; fsmStart(); }
  else if (!strcmp(cmd, "stop"))   { halted = true; stopMotors(); Serial.println(F("HALTED (type resume)")); }
  else if (!strcmp(cmd, "resume")) { halted = false; }
  else if (!strcmp(cmd, "single")) { fsmSetSingle(a1 && !strcmp(a1, "on")); printState(); }
  else if (!strcmp(cmd, "goto"))   { started = true; if (!fsmGotoName(a1)) Serial.println(F("unknown state")); }
  else Serial.println(F("? (type help)"));
}

void debugPoll() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen) { lineBuf[lineLen] = 0; lineLen = 0; handleCommand(lineBuf); }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = tolower(c);
    }
  }
  if ((sIr || sUss || sState) && millis() - lastStream >= 200) {
    lastStream = millis();
    if (sState) printState();
    if (sIr)    printIr();
    if (sUss)   printUss();
  }
}

void setup() {
  Serial.begin(115200);
  setupMotors();
  setupUltrasonics();
  setupIrs();
  Serial.println(F("Ready. Type 'help'."));
}

void loop() {
  updateUltrasonics();
  updateIrs();
  debugPoll();

  if (halted) { stopMotors(); return; }

  if (!started && AUTO_START_MS > 0 && millis() >= AUTO_START_MS) {
    started = true;
    fsmStart();
  }
  if (started) fsmRun();
}