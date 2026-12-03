// irFront = front wall, irBack = RIGHT wall.
// Figure 1: north + east walls are BLACK, west + south walls are WHITE.
// The table below matches that only if the IR modules read 1 on WHITE with the current wiring
// (check once: put the robot at the origin, both IRs must read 1). If they read 1 on black,
// swap the 0/1 pattern of each line (or flip the ! in ir.ino).
//
// Robot sits in a corner with the wall on its right and one ahead:
//   front white, right white -> origin, facing south
//   front black, right black -> (1.5,1.5), facing north
//   front black, right white -> (1.5,0),   facing east    (as read: !irFront && irBack)
//   front white, right black -> (0,1.5),   facing west    (as read:  irFront && !irBack)
void identifyCorner() {
  stopMotors();

  if ( irFront &&  irBack) { pose.x = 0.0; pose.y = 0.0; pose.theta = 270; } // origin, facing south
  if (!irFront && !irBack) { pose.x = 1.5; pose.y = 1.5; pose.theta =  90; } // facing north
  if (!irFront &&  irBack) { pose.x = 1.5; pose.y = 0.0; pose.theta =   0; } // facing east
  if ( irFront && !irBack) { pose.x = 0.0; pose.y = 1.5; pose.theta = 180; } // facing west

  pose.known = true;
}

void applyTurnToHeading() {
  pose.theta += 90;
  if (pose.theta >= 360) pose.theta -= 360;
}