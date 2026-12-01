// =====================================================================
// FSM  - the only file that knows the order of the states.
//
//  IDLE -> WALL_APPROACH_1 -> TURN_90 -> WALL_APPROACH_2 -> IDENTIFY -> DONE
//
// Each state module offers  xxxEnter()  and  xxxUpdate() (returns true when
// finished). main.ino only calls fsmStart() / fsmRun() / debug helpers.
// =====================================================================
const int ST_IDLE = 0, ST_WA1 = 1, ST_T90 = 2, ST_WA2 = 3, ST_ID = 4, ST_DONE = 5;

int  fsmState = ST_IDLE;
bool fsmSingle = false;            // true: run one state, then go back to IDLE

const char* fsmStateName() {
  switch (fsmState) {
    case ST_IDLE: return "IDLE";
    case ST_WA1:  return "WALL_APPROACH_1";
    case ST_T90:  return "TURN_90";
    case ST_WA2:  return "WALL_APPROACH_2";
    case ST_ID:   return "IDENTIFY";
    case ST_DONE: return "DONE";
  }
  return "?";
}

void fsmEnter(int s) {
  fsmState = s;
  Serial.print(F("STATE -> ")); Serial.println(fsmStateName());
  switch (s) {
    case ST_WA1:  wa1Enter();      break;
    case ST_T90:  turn90Enter();   break;
    case ST_WA2:  wa2Enter();      break;
    case ST_ID:   identifyEnter(); break;
    default:      stopMotors();    break;
  }
}

// go to the next state (or back to IDLE in single-step mode)
void fsmNext(int s) { fsmEnter(fsmSingle ? ST_IDLE : s); }

void fsmStart() { fsmEnter(ST_WA1); }

void fsmSetSingle(bool on) { fsmSingle = on; }
bool fsmIsSingle()         { return fsmSingle; }

// jump to a state by short name (used by the serial "goto" command)
bool fsmGotoName(const char *n) {
  if (!n) return false;
  if      (!strcmp(n, "a1"))   fsmEnter(ST_WA1);
  else if (!strcmp(n, "t90"))  fsmEnter(ST_T90);
  else if (!strcmp(n, "a2"))   fsmEnter(ST_WA2);
  else if (!strcmp(n, "id"))   fsmEnter(ST_ID);
  else if (!strcmp(n, "idle")) fsmEnter(ST_IDLE);
  else return false;
  return true;
}

// call every loop()
void fsmRun() {
  switch (fsmState) {
    case ST_IDLE:                                       break;
    case ST_WA1:  if (wa1Update())      fsmNext(ST_T90); break;
    case ST_T90:  if (turn90Update())   fsmNext(ST_WA2); break;
    case ST_WA2:  if (wa2Update())      fsmNext(ST_ID);  break;
    case ST_ID:   if (identifyUpdate()) fsmNext(ST_DONE); break;
    case ST_DONE: stopMotors();                          break;
  }
}