// =============================================================================
// RobotV2: maze run, traffic light, bottle pickup and return (ENGG*6090 project)
//
// How it gets through the maze
//   OUTBOUND   Follows the RIGHT wall from the start depot.
//              - wall-following PD keeps it centred, so it doesn't scrape walls
//                (side sensors are at 45 deg: their readings are converted to
//                the sideways distance, and they also see a little ahead)
//              - a wall ahead: turn toward the more open side (judged while
//                approaching). Blocked after the turn: try the other side.
//                Blocked both ways = dead end.
//              - an opening on the right mid-corridor: drive to its middle and
//                turn in (only after driving a bit since the last turn)
//              - too close to anything: stop, back up, turn away a little
//              Until the light is passed it watches the traffic light (sensor
//              LED off): RED = stop and wait, GREEN = go.
//              The light counts as passed after RED -> GREEN, or after turn
//              LIGHT_PASSED_AFTER_TURN. The arm then moves to its grab home.
//   PICKUP     The first wall after turn BOTTLE_AFTER_TURN (or any dead end
//              after the light) is the bottle: line up the
//              distance, run the arm's blue-tape scan + pickup, spin 180.
//   RETURNING  Replays the outbound turns in reverse, mirrored (a right turn
//              on the way out = a left turn on the way back), each one at a
//              wall ahead or at an opening on that side once roughly that
//              leg's length is driven. After the last one, the next wall (a
//              dead end) is the start depot: back off and set the bottle down.
//              (No usable route record: follows the left wall instead.)
//
// Files: config.h (all settings), Motors.ino, Sensors.ino,
//        arm_grab.cpp / arm_grab.h (arm, unchanged from the Robot sketch)
//
// Serial Monitor (115200, Newline) commands, for testing and tuning:
//   go / stop        start or stop the run (it also starts by itself after
//                    START_DELAY_MS unless you send stop first)
//   sensors          print distances for 5 s      light   print light readings for 5 s
//   r90 / l90 / u180 test turns (tune MS_PER_90 / MS_PER_180)
//   fwd              drive 50 cm by time (tune MS_PER_CM)
//   follow           wall-follow for 5 s (tune KP / KD), no turns
//   pickup           run the bottle pickup here      armstart / armhome   arm poses
//   lighton / lightoff   white scan lights (NeoPixels on pin 13)
// =============================================================================

#include <Wire.h>
#include <Adafruit_TCS34725.h>
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "arm_grab.h"

Phase phase = WAITING;
bool autoStartCancelled = false;
bool lightPassed = false;
bool haveBottle = false;
int  turnCount = 0;
int  openCount = 0;                   // opening readings in a row (filters glitches)
float distSinceTurn = 0;              // rough cm driven since the last turn
int  quickTurns = 0;                  // turns in a row with almost no driving between
float aheadLeft = 0, aheadRight = 0;  // most open side readings seen while
                                      // approaching the wall ahead
unsigned long lastDriveMs = 0;
float frontIgnoreBelow = 0;           // > 0 while the carried bottle blocks the front sensor

// Route memory: every turn on the way out (+1 right, -1 left) and roughly how
// far it drove before it. The way back replays them in reverse, mirrored.
const int MAX_ROUTE = 30;
int8_t routeDir[MAX_ROUTE];
float  routeSeg[MAX_ROUTE + 1];       // routeSeg[i] = cm driven before turn i;
                                      // routeSeg[routeLen] = last turn -> bottle
int  routeLen = 0;
bool routeValid = true;               // false if the record can't be trusted
int  returnIdx = -1;                  // outbound turn to undo next (counts down)

float lastError = 0;                  // wall-following PD memory
unsigned long lastFollowMs = 0;

// ---- Traffic light ------------------------------------------------------------

void passLight() {
  if (lightPassed) return;
  lightPassed = true;
  stopMotors();
  Serial.println("Light passed: raising the arm");
  armHome();
}

// Call often while driving outbound. If the light is red: stops and waits
// here until it's green. Returns false if it had to wait.
bool checkTrafficLight() {
  if (phase != OUTBOUND || lightPassed) return true;

  static unsigned long lastCheck = 0;
  static int redCount = 0;
  if (millis() - lastCheck < LIGHT_CHECK_MS) return true;
  lastCheck = millis();

  if (readLight(false) == LIGHT_RED) redCount++; else redCount = 0;
  if (redCount < RED_CONFIRM) return true;

  // Red: stop and wait for green.
  stopMotors();
  Serial.println("RED light: stopped");
  int greenCount = 0;
  while (greenCount < GREEN_CONFIRM) {
    delay(LIGHT_CHECK_MS);
    if (readLight(false) == LIGHT_GREEN) greenCount++; else greenCount = 0;
    if (Serial.available()) return false;       // let a "stop" command through
  }
  Serial.println("GREEN light: go");
  redCount = 0;
  passLight();
  return false;
}

// ---- Turns ----------------------------------------------------------------------

void countTurn(const char *what, int dir) {
  turnCount++;
  Serial.print("Turn "); Serial.print(turnCount); Serial.print(": "); Serial.println(what);

  if (phase == OUTBOUND) {
    if (routeLen < MAX_ROUTE) {
      routeSeg[routeLen] = distSinceTurn;
      routeDir[routeLen++] = dir;
    } else {
      routeValid = false;
    }
    if (turnCount >= LIGHT_PASSED_AFTER_TURN) passLight();
  } else if (phase == RETURNING && returnIdx >= 0) {
    returnIdx--;
  }
}

// On the way back: the direction of the next turn to make (the mirror of the
// outbound turn being undone). 0 = no more turns / no route to replay.
int expectedReturnDir() {
  if (phase != RETURNING || !routeValid || returnIdx < 0) return 0;
  return -routeDir[returnIdx];
}

// Before turning: stop and back up if the wall ahead is too close.
void prepareTurn() {
  stopMotors();
  unsigned long t0 = millis();
  while (readFront() < TURN_CLEAR_CM && millis() - t0 < 1500) {
    driveNow(-MIN_WHEEL_PWM, -MIN_WHEEL_PWM);
    delay(30);
  }
  stopMotors();
}

// After turning: fresh start for steering and the counters.
void finishTurn() {
  if (distSinceTurn < 25) quickTurns++; else quickTurns = 0;
  if (quickTurns >= 3) Serial.println("Lots of turns without driving: ignoring side openings for a bit");
  distSinceTurn = 0;
  aheadLeft = aheadRight = 0;
  openCount = 0;
  lastError = 0;
  lastFollowMs = 0;
  lastDriveMs = 0;
}

// True if the front sensor sees room to drive (raw readings: the filter would
// remember the wall from before the turn).
bool frontClear() {
  float best = 0;
  for (int i = 0; i < 3; i++) {
    best = max(best, readFront());
    delay(15);
  }
  return best > DEAD_END_FRONT_CM;
}

// Same, but if blocked also looks WIGGLE_DEG either side: a timed turn that
// came up a bit short or long points the sensor at the new corridor's wall.
// Ends facing the original direction.
bool frontClearWiggle() {
  if (frontClear()) return true;
  spin(WIGGLE_DEG);
  bool clear = frontClear();
  spin(-WIGGLE_DEG);
  if (clear) return true;
  spin(-WIGGLE_DEG);
  clear = frontClear();
  spin(WIGGLE_DEG);
  return clear;
}

// Wall ahead: turn toward whichever side was more open. If that turns out
// blocked, try the other side. Blocked both ways = dead end.
void turnAtWall(const Distances &d) {
  // After the last turn into the bottle hallway, the wall ahead is the bottle.
  if (phase == OUTBOUND && lightPassed && turnCount >= BOTTLE_AFTER_TURN) {
    Serial.print("Wall ahead after turn "); Serial.print(turnCount); Serial.println(": the bottle");
    pickUpBottle();
    return;
  }

  // On the way back, after undoing every outbound turn, the wall ahead is the
  // start depot.
  if (phase == RETURNING && routeValid && returnIdx < 0) {
    Serial.println("All turns retraced: start depot");
    depositBottle();
    return;
  }

  // The side readings right at the wall are spoiled (the 45 deg sensors see the
  // wall ahead), so use the most open readings from the approach as well.
  float left  = max(aheadLeft,  d.left);
  float right = max(aheadRight, d.right);
  int first = (right >= left) ? 1 : -1;       // +1 = right, -1 = left
  int planned = expectedReturnDir();
  if (planned != 0) first = planned;          // way back: make the recorded turn
  Serial.print("Wall ahead. Left "); Serial.print(left, 0);
  Serial.print(" Right "); Serial.print(right, 0);
  Serial.print(first > 0 ? " -> right" : " -> left");
  Serial.println(planned != 0 ? " (retracing route)" : "");

  // A real dead end has walls on both sides all the way in. If either side
  // looked open while approaching, this is a corner, never a dead end.
  bool sawSides = aheadLeft > 0 || aheadRight > 0;
  bool sidesClosed = !sawSides || (aheadLeft < OPEN_CM && aheadRight < OPEN_CM);

  prepareTurn();
  spin(90 * first);
  if (frontClearWiggle()) { countTurn(first > 0 ? "right at wall" : "left at wall", first); finishTurn(); return; }

  spin(-180 * first);                          // blocked: look the other way
  if (frontClearWiggle()) { countTurn(first > 0 ? "left at wall" : "right at wall", -first); finishTurn(); return; }

  if (!sidesClosed) {
    // Both looked blocked, but a side was open on the way in: trust that and
    // take the more open side (the turns were probably just off).
    spin(180 * first);
    Serial.println("Both turns read blocked, but a side was open on approach: going anyway");
    countTurn(first > 0 ? "right at wall" : "left at wall", first);
    finishTurn();
    return;
  }

  spin(90 * first);                            // dead end: face the way we came in
  Serial.println("Dead end confirmed (sides closed on approach, blocked both ways)");
  if (phase == OUTBOUND && lightPassed) { pickUpBottle(); return; }
  if (phase == RETURNING)               { depositBottle(); return; }
  spin(180);
  Serial.println("Dead end: turned around (route memory off: way back uses the left wall)");
  routeValid = false;
  finishTurn();
}

// Opening on the followed side: turn in and drive one maze square into it.
// If it's not really open (front blocked after the turn), turn back.
void turnIntoOpening(int dir) {
  prepareTurn();
  spin(90 * dir);
  if (!frontClear()) {
    spin(-90 * dir);
    Serial.println("Opening was false: turned back");
    finishTurn();
    distSinceTurn = MIN_STRAIGHT_CM;           // allow the next real opening
    return;
  }
  countTurn(dir > 0 ? "right into opening" : "left into opening", dir);
  finishTurn();
  driveForward(CELL_CM, dir > 0);
  distSinceTurn += CELL_CM;
}

// ---- End points -----------------------------------------------------------------

void pickUpBottle() {
  stopMotors();
  Serial.println("Bottle: lining up");
  approachFront(BOTTLE_STOP_CM);
  colourLED(true);                              // the arm's scan uses the LED...
  scanLight(true);                              // ...plus the white NeoPixels
  for (int i = 0; i < PICKUP_TRIES && !haveBottle; i++) haveBottle = armPickUpBlue();
  scanLight(false);
  Serial.println(haveBottle ? "Bottle: got it" : "Bottle: pickup failed, going back anyway");

  routeSeg[routeLen] = distSinceTurn;           // last turn -> bottle
  returnIdx = routeLen - 1;
  Serial.print("Returning: retracing "); Serial.print(routeLen); Serial.print(" turns:");
  for (int i = routeLen - 1; i >= 0; i--) Serial.print(routeDir[i] > 0 ? " L" : " R");
  Serial.println(routeValid ? "" : " (route memory off: following the left wall)");

  spin(180);
  checkBottleShadow();
  phase = RETURNING;
  turnCount = 0;
  finishTurn();
}

// After the pickup and turn-around (facing down the open hallway): if the
// front sensor reads something very close every time, it's the carried bottle.
// Ignore readings that close until the bottle is put down.
void checkBottleShadow() {
  float most = 0;
  for (int i = 0; i < 5; i++) {
    most = max(most, readUltrasonic(FRONT_TRIG, FRONT_ECHO));
    delay(20);
  }
  if (most < BOTTLE_SHADOW_CM) {
    frontIgnoreBelow = most + 3;
    Serial.print("Front sensor sees the carried bottle at "); Serial.print(most, 0);
    Serial.println(" cm: ignoring readings that close on the way back");
  }
}

void depositBottle() {
  stopMotors();
  Serial.println("Start depot reached: placing the bottle");
  // Make room in front for the arm to reach out and down.
  unsigned long t0 = millis();
  while (readFront() < PLACE_FRONT_CM && millis() - t0 < 2000) {
    driveNow(-MIN_WHEEL_PWM, -MIN_WHEEL_PWM);
    delay(30);
  }
  stopMotors();
  frontIgnoreBelow = 0;                         // bottle about to leave the sensor's view
  if (!armPlaceDown()) armOpenGripper();
  phase = DONE;
  Serial.println("DONE");
}

// ---- Wall following ---------------------------------------------------------------

// PD steering to stay centred (two walls) or SIDE_TARGET_CM off one wall.
// Returns the correction: + = steer left. Side distances are sideways ones.
int wallSteer(const Distances &d, bool followRight) {
  float error;
  bool leftWall = d.left < OPEN_CM, rightWall = d.right < OPEN_CM;
  if (d.left < BOTH_WALLS_CM && d.right < BOTH_WALLS_CM) error = (d.left - d.right) / 2;
  else if (followRight && rightWall)  error = SIDE_TARGET_CM - d.right;
  else if (!followRight && leftWall)  error = d.left - SIDE_TARGET_CM;
  else if (rightWall)                 error = SIDE_TARGET_CM - d.right;
  else if (leftWall)                  error = d.left - SIDE_TARGET_CM;
  else                                error = 0;   // no walls: straight

  unsigned long now = millis();
  float dt = (now - lastFollowMs) / 1000.0;
  float dErr = (lastFollowMs && dt > 0 && dt < 0.5) ? (error - lastError) / dt : 0;
  lastError = error;
  lastFollowMs = now;
  return constrain((int)(KP * error + KD * dErr), -MAX_STEER, MAX_STEER);
}

// One wall-following drive step: slower when a wall is close ahead or beside.
void followWalls(const Distances &d, bool followRight) {
  int steer = wallSteer(d, followRight);
  bool tight = d.front < FRONT_SLOW_CM || d.left < SIDE_TARGET_CM / 2 || d.right < SIDE_TARGET_CM / 2;
  int base = tight ? SLOW_PWM : DRIVE_PWM;
  drive(max(MIN_WHEEL_PWM, base - steer), max(MIN_WHEEL_PWM, base + steer));

  // Rough distance driven (for "how long since the last turn").
  unsigned long now = millis();
  if (lastDriveMs && now - lastDriveMs < 300) distSinceTurn += (now - lastDriveMs) / MS_PER_CM * base / DRIVE_PWM;
  lastDriveMs = now;
}

// ---- One navigation step ---------------------------------------------------------

void navigate() {
  if (!checkTrafficLight()) { lastDriveMs = 0; return; }   // waited at a red

  // Outbound: follow the right wall. Way back: follow the side of the next
  // recorded turn (so its opening is seen), or the left wall without a route.
  int planned = expectedReturnDir();
  bool followRight = (phase == OUTBOUND) || planned > 0;
  Distances d = readDistances();
  bool followOpen = (followRight ? d.right : d.left) > OPEN_CM;

  // Safety first: about to touch a wall.
  if (tooClose(d)) {
    escape(d);
    lastFollowMs = 0;
    lastDriveMs = 0;
    openCount = 0;
    return;
  }

  // Approaching a wall: remember how open each side looked (used to pick the
  // turn direction, since right at the wall the angled sensors see the wall).
  if (d.front > FRONT_TURN_CM + 5 && d.front <= FRONT_TURN_CM + 40) {
    aheadLeft  = max(aheadLeft,  d.left);
    aheadRight = max(aheadRight, d.right);
  }

  // Wall ahead: turn toward the more open side.
  if (d.front <= FRONT_TURN_CM) { turnAtWall(d); return; }

  // Opening on the followed side, mid-corridor: only after driving a bit since
  // the last turn (stops it spinning in open areas), not close to a wall ahead,
  // and seen OPEN_CONFIRM times in a row.
  bool allowed = distSinceTurn >= MIN_STRAIGHT_CM && d.front > FRONT_TURN_CM + 25 &&
                 (quickTurns < 3 || distSinceTurn >= 2 * MIN_STRAIGHT_CM);
  if (phase == RETURNING && routeValid) {
    // Only the recorded turn, and only once roughly that leg's length is driven.
    allowed = allowed && planned != 0 &&
              distSinceTurn >= RETURN_LEG_FRACTION * routeSeg[returnIdx + 1];
  }
  if (followOpen && allowed) {
    if (++openCount >= OPEN_CONFIRM) {
      openCount = 0;
      driveForward(OPEN_ADVANCE_CM, followRight);
      distSinceTurn += OPEN_ADVANCE_CM;
      turnIntoOpening(followRight ? 1 : -1);
      return;
    }
  } else {
    openCount = 0;
  }

  followWalls(d, followRight);
}

// ---- Serial test commands --------------------------------------------------------

void startRun() {
  phase = OUTBOUND;
  lightPassed = false;
  haveBottle = false;
  turnCount = 0;
  openCount = 0;
  quickTurns = 0;
  routeLen = 0;
  routeValid = true;
  frontIgnoreBelow = 0;
  returnIdx = -1;
  distSinceTurn = 0;
  aheadLeft = aheadRight = 0;
  lastDriveMs = 0;
  lastError = 0;
  lastFollowMs = 0;
  colourLED(false);
  Serial.println("RUN: outbound (right wall)");
}

void handleCommand(String cmd) {
  stopMotors();
  if (cmd == "go") { startRun(); return; }
  phase = WAITING;
  autoStartCancelled = true;

  if (cmd == "stop") Serial.println("Stopped");
  else if (cmd == "sensors") {
    for (int i = 0; i < 25; i++) { printDistances(readDistances()); delay(150); }
  }
  else if (cmd == "light") {
    colourLED(false);
    for (int i = 0; i < 25; i++) { readLight(true); delay(200); }
  }
  else if (cmd == "r90")  spin(90);
  else if (cmd == "l90")  spin(-90);
  else if (cmd == "u180") spin(180);
  else if (cmd == "fwd") {
    driveNow(DRIVE_PWM, DRIVE_PWM);
    delay((unsigned long)(50 * MS_PER_CM));
    stopMotors();
    Serial.println("Drove 50 cm by time: measure it and adjust MS_PER_CM");
  }
  else if (cmd == "follow") {
    unsigned long t0 = millis();
    lastFollowMs = 0;
    while (millis() - t0 < 5000) {
      Distances d = readDistances();
      if (d.front <= FRONT_TURN_CM || tooClose(d)) break;
      followWalls(d, true);
    }
    stopMotors();
  }
  else if (cmd == "pickup") { colourLED(true); scanLight(true); armPickUpBlue(); scanLight(false); }
  else if (cmd == "lighton")  scanLight(true);
  else if (cmd == "lightoff") scanLight(false);
  else if (cmd == "armstart") armStart();
  else if (cmd == "armhome")  armHome();
  else Serial.println("Commands: go stop sensors light r90 l90 u180 fwd follow pickup armstart armhome");
}

// ---------------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  motorsBegin();
  sensorsBegin();
  scanLightBegin();
  armBegin();
  armStart();                                   // low, tilted pose for seeing the light
  Serial.println("RobotV2 ready. Send stop to cancel the auto start.");
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length()) handleCommand(cmd);
    return;
  }

  if (phase == WAITING && AUTO_START && !autoStartCancelled && millis() > START_DELAY_MS) startRun();
  if (phase == OUTBOUND || phase == RETURNING) navigate();
}
