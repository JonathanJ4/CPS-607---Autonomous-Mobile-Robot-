// =====================================================================
// STATE: IDENTIFY
// Robot is stopped in a corner, wall on the right. Read:
//   front wall colour (front IR, majority over 300 ms)
//   right wall colour (votes from approach 2, fallback: approach 1 colour)
// The ordered pair (right, front) is unique per corner (travelling CCW):
//   right W, front B -> corner (150,0)    heading +x (dir 0)
//   right B, front B -> corner (150,150)  heading +y (dir 1)
//   right B, front W -> corner (0,150)    heading -x (dir 2)
//   right W, front W -> corner (0,0)      heading -y (dir 3)
// =====================================================================
const float ID_ARENA        = 150.0;  // cm  (MEASURE the real arena)
const float ID_FRONT_OFFSET = 6.0;    // cm, front US ahead of the axle centre
const float ID_RIGHT_OFFSET = 7.0;    // cm, right US out from the centre line
const unsigned long ID_SETTLE_MS = 250;
const unsigned long ID_SAMPLE_MS = 300;
const int ID_MIN_VOTES = 5;

unsigned long idT0 = 0;
int  idW = 0, idN = 0;
bool idRightWhite = false, idFrontWhite = false;
float idX = 0, idY = 0;
int   idDir = 0;

void identifyEnter() {
  idT0 = millis();
  idW = idN = 0;
}

// call every loop; returns true when finished
bool identifyUpdate() {
  unsigned long dt = millis() - idT0;
  if (dt < ID_SETTLE_MS) return false;
  if (dt < ID_SETTLE_MS + ID_SAMPLE_MS) {         // sample front IR
    idN++;
    if (irFrontIsWhite()) idW++;
    return false;
  }

  idFrontWhite = (idN > 0 && idW * 2 > idN);
  idRightWhite = (wa2IrVotes() >= ID_MIN_VOTES) ? wa2RightWhite() : wa1WallWhite();

  float dFront = frontDist();
  if (dFront > 30) dFront = 5.0;                  // lost echo at the wall
  float dRight = rightWallValid(30.0) ? rightWallDist() : wa2LastRightDist();
  float f = dFront + ID_FRONT_OFFSET;             // robot centre -> front wall
  float r = dRight + ID_RIGHT_OFFSET;             // robot centre -> right wall

  if (idRightWhite && !idFrontWhite)       { idX = ID_ARENA - f; idY = r;             idDir = 0; }
  else if (!idRightWhite && !idFrontWhite) { idX = ID_ARENA - r; idY = ID_ARENA - f;  idDir = 1; }
  else if (!idRightWhite && idFrontWhite)  { idX = f;            idY = ID_ARENA - r;  idDir = 2; }
  else                                     { idX = r;            idY = f;             idDir = 3; }

  Serial.print(F("IDENTIFY right_white=")); Serial.print(idRightWhite);
  Serial.print(F(" front_white="));         Serial.print(idFrontWhite);
  Serial.print(F(" right_votes="));         Serial.print(wa2IrVotes());
  Serial.print(F(" -> pose x="));           Serial.print(idX);
  Serial.print(F(" y="));                   Serial.print(idY);
  Serial.print(F(" dir="));                 Serial.println(idDir);
  return true;
}

float idPoseX()   { return idX; }
float idPoseY()   { return idY; }
int   idPoseDir() { return idDir; }