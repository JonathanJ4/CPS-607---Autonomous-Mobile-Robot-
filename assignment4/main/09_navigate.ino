// // =====================================
// // NAVIGATION: greedy (Manhattan) waypoint visiting
// // Each waypoint = x leg, then y leg. Each leg:
// //   turn (left 90s) to face it -> drive with PID -> stop on front ultrasonic
// // =====================================

// const uint8_t WP_COUNT = 3;
// const float WP_X[WP_COUNT] = { 1.25, 0.25, 1.25 };   // metres
// const float WP_Y[WP_COUNT] = { 1.25, 0.75, 0.25 };
// static bool wpVisited[WP_COUNT] = { false, false, false };

// // ---- Tunables ----
// const float         WP_TOL_CM               = 3.0;   // legs shorter than this are skipped
// const float         FRONT_SENSOR_OFFSET_CM  = 0.0;   // front sensor to robot centre
// const float         NAV_STOP_MARGIN_CM      = 1.5;   // stop this early to allow for coasting
// const float         NAV_SLOW_DIST_CM        = 15.0;  // slow down this close to the stop point
// const int           NAV_SLOW_PWM            = 120;
// const float         CLOSED_TURN_MAX_FRONT_CM = 80.0; // wall closer than this -> sensor-guided turn
// const unsigned long OPEN_TURN_MS            = 500;   // CALIBRATE: time for ~90 deg with no wall
// const unsigned long ARRIVE_PAUSE_MS         = 1000;

// enum NavState { NAV_PICK, NAV_TURN, NAV_DRIVE, NAV_ARRIVED };
// static NavState      navState   = NAV_PICK;
// static int           navTarget  = -1;
// static uint8_t       navLeg     = 0;      // 0 = x leg, 1 = y leg
// static int           navDesiredHeading = 0;
// static float         navStopFrontCm    = 0;
// static bool          navLegStarted = false;
// static bool          navHoldWall   = false;
// static bool          navTurning    = false;
// static bool          navTurnClosed = false;
// static bool          navPausing    = false;
// static unsigned long navMs         = 0;

// static int headingInt() {
//   return ((int)robotPose.headingDeg % 360 + 360) % 360;
// }

// // nearest unvisited waypoint by Manhattan distance (-1 = none left)
// static int pickNearest() {
//   int best = -1;
//   float bestD = 1e9;
//   for (uint8_t i = 0; i < WP_COUNT; i++) {
//     if (wpVisited[i]) continue;
//     float d = fabs(WP_X[i] - robotPose.x) + fabs(WP_Y[i] - robotPose.y);
//     if (d < bestD) { bestD = d; best = i; }
//   }
//   return best;
// }

// // Work out the heading and front-sensor stop distance for the current leg.
// // Returns false if the leg is already (nearly) done.
// static bool planLeg() {
//   float tx = WP_X[navTarget], ty = WP_Y[navTarget];
//   float dx = tx - robotPose.x;
//   float dy = ty - robotPose.y;
//   float wallDist;   // metres from the wall we face to the target coordinate

//   if (navLeg == 0) {
//     if (fabs(dx) * 100.0 < WP_TOL_CM) return false;
//     if (dx > 0) { navDesiredHeading = 0;   wallDist = ARENA_M - tx; }
//     else        { navDesiredHeading = 180; wallDist = tx; }
//   } else {
//     if (fabs(dy) * 100.0 < WP_TOL_CM) return false;
//     if (dy > 0) { navDesiredHeading = 90;  wallDist = ARENA_M - ty; }
//     else        { navDesiredHeading = 270; wallDist = ty; }
//   }
//   navStopFrontCm = wallDist * 100.0 + FRONT_SENSOR_OFFSET_CM;
//   return true;
// }

// static void startLeg(uint8_t leg) {
//   navLeg = leg;
//   navLegStarted = false;
//   if (planLeg())      navState = NAV_TURN;
//   else if (leg == 0)  startLeg(1);          // no x movement needed
//   else                navState = NAV_ARRIVED;
// }

// // One left 90. Wall close in front -> use the right-sensor parallel check
// // (the wall we face ends up on our right). Otherwise timed open-loop spin.
// static bool navTurnLeft() {
//   if (!navTurning) {
//     navTurning    = true;
//     navTurnClosed = (ultraFrontCm > 0 && ultraFrontCm < CLOSED_TURN_MAX_FRONT_CM);
//     navMs         = millis();
//   }

//   bool done;
//   if (navTurnClosed) {
//     done = turn90();
//   } else {
//     turnLeftInPlace();
//     done = (millis() - navMs >= OPEN_TURN_MS);
//     if (done) stopMotors();
//   }

//   if (done) navTurning = false;
//   return done;
// }

// // Call every loop. Returns true when every waypoint has been visited.
// bool updateNavigation() {
//   switch (navState) {

//     case NAV_PICK:
//       navTarget = pickNearest();
//       if (navTarget < 0) { stopMotors(); return true; }
//       Serial.print(F("NAV: heading to waypoint ")); Serial.print(navTarget + 1);
//       Serial.print(F(" ("));  Serial.print(WP_X[navTarget], 2);
//       Serial.print(F(", "));  Serial.print(WP_Y[navTarget], 2);
//       Serial.println(F(")"));
//       startLeg(0);
//       break;

//     case NAV_TURN: {
//       int h = headingInt();
//       if (h == navDesiredHeading) { navState = NAV_DRIVE; break; }
//       if (navTurnLeft()) robotPose.headingDeg = (h + 90) % 360;
//       break;
//     }

//     case NAV_DRIVE: {
//       bool rightOk = ultraRightFrontCm > 0 && ultraRightBackCm > 0;

//       if (!navLegStarted) {
//         navLegStarted = true;
//         resetWallFollow1();
//         navHoldWall = rightOk;                       // only hold a wall we can see at the start
//         if (rightOk) wf1TargetCm = (ultraRightFrontCm + ultraRightBackCm) / 2.0;
//       }

//       // PID along the wall if there is one, otherwise drive straight
//       if (navHoldWall && rightOk) {
//         wallFollow1();
//       } else {
//         errorDistance = 0; errorHeading = 0; correction = 0;
//       }

//       bool  haveFront = ultraFrontCm > 0;
//       float remaining = ultraFrontCm - navStopFrontCm;

//       if (haveFront && remaining <= NAV_STOP_MARGIN_CM) {
//         stopMotors();
//         if (navLeg == 0) { robotPose.x = WP_X[navTarget]; startLeg(1); }
//         else             { robotPose.y = WP_Y[navTarget]; navState = NAV_ARRIVED; }
//       } else {
//         int base = (haveFront && remaining < NAV_SLOW_DIST_CM) ? NAV_SLOW_PWM : BASE_PWM;
//         moveForward((base + (int)correction) * LEFT_BIAS,
//                     (base - (int)correction) * RIGHT_BIAS);
//       }
//       break;
//     }

//     case NAV_ARRIVED:
//       stopMotors();
//       if (!navPausing) {
//         navPausing = true;
//         navMs = millis();
//         robotPose.x = WP_X[navTarget];
//         robotPose.y = WP_Y[navTarget];
//         wpVisited[navTarget] = true;
//         Serial.print(F("NAV: WAYPOINT ")); Serial.print(navTarget + 1);
//         Serial.println(F(" REACHED"));
//       } else if (millis() - navMs >= ARRIVE_PAUSE_MS) {
//         navPausing = false;
//         navState = NAV_PICK;
//       }
//       break;
//   }
//   return false;
// }