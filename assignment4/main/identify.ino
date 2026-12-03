// irFront = front wall, irBack = right wall (1 = black)
// theta: 0 = east, 90 = north, 180 = west, 270 = south
void identifyCorner() {
  stopMotors();

  if (irFront && irBack) { pose.x = 0.0; pose.y = 0.0; pose.theta = 270; } // facing south
  if ( !irFront &&  !irBack) { pose.x = 1.5; pose.y = 1.5; pose.theta =  90; } // facing north
  if ( !irFront && irBack) { pose.x = 1.5; pose.y = 0.0; pose.theta =   0; } // facing east
  if (irFront &&  !irBack) { pose.x = 0.0; pose.y = 1.5; pose.theta = 180; } // facing west

  pose.known = true;
}

void applyTurnToHeading() {
  pose.theta += 90;
  if (pose.theta >= 360) pose.theta -= 360;
}