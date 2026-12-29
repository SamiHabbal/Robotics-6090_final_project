// Robot arm: grab home + blue bottle pickup (from the green_scan_test sketch).
// Only the functions in arm_grab.h are visible to the rest of the robot code;
// everything here is `static` so it can't clash with navigation/motor names.
//
// Servos on the PCA9685 (I2C 0x40): base 12, shoulder 13, elbow 14, wrist 15,
// gripper 9. Colour sensor: the TCS34725 set up in Sensors.ino.

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_TCS34725.h>
#include <math.h>
#include "arm_grab.h"

// ---- Channels -------------------------------------------------------------
static const int BASE_CH = 12, SHOULDER_CH = 13, ELBOW_CH = 14, WRIST_CH = 15, GRIPPER_CH = 9;

// ---- Arm lengths (cm) -----------------------------------------------------
static const float L1 = 10.2;                 // shoulder -> elbow
static const float L2 = 12.0;                 // elbow -> wrist
static const float L3 = 14.0;                 // wrist -> gripper fingertips
static const float SHOULDER_Z = 9.2;          // shoulder height above the base plate

// ---- Calibration: pulse = 1500 + (angle - angleAt1500) * usPerDeg ---------
static const float SHOULDER_AT_1500 = 92.7,  SHOULDER_US_PER_DEG = 8.84;
static const float ELBOW_AT_1500    = -35.3, ELBOW_US_PER_DEG    = 10.09;
static const float WRIST_AT_1500    = 18.0,  WRIST_US_PER_DEG    = 9.05;

// Base: 1300 = facing forward. If "left" turns it right, make this -10.0.
static const float BASE_FORWARD_US = 1300, BASE_US_PER_DEG = 10.0;

// ---- Gripper --------------------------------------------------------------
static const int GRIPPER_OPEN_US   = 1700;
static const int GRIPPER_CLOSED_US = 2000;

// ---- Grab -----------------------------------------------------------------
static const float HOME_X = 16.0;             // home: gripper tip distance from base (cm)
static const float HOME_Z = 20.0;             // gripper tip height (cm)
static const float START_X = 19.0;            // start pose (before the light): 5 cm
static const float START_Z = 15.0;            // lower than home. Further in at this
static const float START_PITCH = -10.0;       // height and the elbow servo hits its limit.
                                              // Pitch: gripper tilted 10 deg down.
static const float START_BASE_DEG = 0.0;      // start pose: base facing forward
static const float SCAN_X = 20.0;             // tip distance while scanning (cm)
static const float SCAN_Z = 19.0;             // tip height while scanning (cm)
static const float GRAB_X = 26.0;             // tip distance when it closes (cm)
static const float GRAB_Z = 21.0;             // tip height when it closes (cm)
static const float PICKUP_LIFT = 2.0;         // lift straight up this much after closing (cm)
static const float CARRY_X = 22.0;            // then carry it just a little pulled in and
static const float CARRY_Z = 24.0;            // raised (low and close = better balance)
static const float PLACE_X = 22.0;            // tip distance when putting the bottle down (cm)

static const float SPEED_CM_S      = 4.0;     // straight-line speed, gripper empty
static const float HOLD_SPEED_CM_S = 2.5;     // straight-line speed, gripper holding
static const float ELBOW_HOLD_DEG  = 5.0;     // raise the elbow this much while holding
static const float SHOULDER_LEAD_DEG = 4.0;   // push the shoulder ahead on the pull back

// ---- Scan -----------------------------------------------------------------
static const int   SCAN_DEG       = 30;       // scan this far left and right
static const int   SCAN_STEP_DEG  = 2;        // read the sensor every 2 deg
static const int   SCAN_POINTS    = 2 * SCAN_DEG / SCAN_STEP_DEG + 1;
static const float BASE_SPEED_DEG_S = 30.0;   // base turning speed between points
static const float SENSOR_OFFSET_DEG = 10.0;   // sensor is off centre: turn this much
                                       // further left (+) / right (-) to grab
static const float BLUE_MIN_RISE = 0.08;     // blue share must be this much (8%) above
                                       // the scan's typical value to count as found
static const int   READS_PER_POINT = 3;       // readings averaged at each scan point
// ---------------------------------------------------------------------------

// From Sensors.ino. The scan turns the sensitivity up, then puts it back.
extern Adafruit_TCS34725 tcs;
extern bool colourSensorReady;

static Adafruit_PWMServoDriver pca(0x40);

static float armX = 0, armZ = 0;              // current gripper tip position (cm)
static float armPitch = 0;                    // gripper tilt (deg, - = down, 0 = level)
static bool homed = false;                    // true after goGrabHome()
static bool holding = false;                  // true while the gripper is closed
static float lastUs[3] = { 0, 0, 0 };         // shoulder, elbow, wrist (0 = not sent yet)
static int gripperUs = 0;
static float baseDeg = 0;                     // + = left, - = right

// ---- Arm ------------------------------------------------------------------

// Shoulder, elbow and wrist pulses that put the gripper tip at (x, z),
// gripper level. Returns false if it can't reach.
static bool armPulses(float x, float z, float us[3], float pitch = 0) {
  float wx = x - L3 * cos(radians(pitch));      // wrist position from the shoulder
  float wz = z - L3 * sin(radians(pitch)) - SHOULDER_Z;
  float c = (wx * wx + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2);
  if (c < -1 || c > 1) return false;

  float elbow    = -acos(c);
  float shoulder = atan2(wz, wx) - atan2(L2 * sin(elbow), L1 + L2 * cos(elbow));
  float shDeg = degrees(shoulder), elDeg = degrees(elbow);
  float wrDeg = pitch - shDeg - elDeg;          // gripper at `pitch` (0 = level)
  if (holding) elDeg += ELBOW_HOLD_DEG;         // counter the extra weight

  us[0] = 1500 + (shDeg - SHOULDER_AT_1500) * SHOULDER_US_PER_DEG;
  us[1] = 1500 + (elDeg - ELBOW_AT_1500)    * ELBOW_US_PER_DEG;
  us[2] = 1500 + (wrDeg - WRIST_AT_1500)    * WRIST_US_PER_DEG;
  for (int i = 0; i < 3; i++) {
    if (us[i] < 500 || us[i] > 2500) return false;
  }
  return true;
}

static void sendArm(const float us[3]) {
  pca.writeMicroseconds(SHOULDER_CH, us[0]);
  pca.writeMicroseconds(ELBOW_CH,    us[1]);
  pca.writeMicroseconds(WRIST_CH,    us[2]);
  for (int i = 0; i < 3; i++) lastUs[i] = us[i];
}

static void sendBase(float deg) {
  pca.writeMicroseconds(BASE_CH, BASE_FORWARD_US + deg * BASE_US_PER_DEG);
  baseDeg = deg;
}

// Smooth 0 -> 1 curve: slow at the start and end of every move.
static float ease(int step, int steps) {
  return (1 - cos(PI * step / steps)) / 2;
}

// Moves the arm joints from where they are to new pulses over about `ms`.
static void easeArmTo(const float target[3], int ms) {
  if (lastUs[0] == 0) {                         // first move after power up
    sendBase(0);
    sendArm(target);
    delay(1000);
    return;
  }
  float start[3] = { lastUs[0], lastUs[1], lastUs[2] };
  int steps = max(1, ms / 20);
  for (int s = 1; s <= steps; s++) {
    float now[3];
    for (int i = 0; i < 3; i++) now[i] = start[i] + (target[i] - start[i]) * ease(s, steps);
    sendArm(now);
    delay(20);
  }
}

// Turns the base smoothly to `deg` (+ = left, - = right).
static void turnBase(float deg) {
  float start = baseDeg;
  int steps = max(1, (int)(fabs(deg - start) / BASE_SPEED_DEG_S * 50));   // 20 ms steps
  for (int s = 1; s <= steps; s++) {
    sendBase(start + (deg - start) * ease(s, steps));
    delay(20);
  }
}

static void armBeginDriver() {
  Wire.begin();
  pca.begin();
  pca.setOscillatorFrequency(27000000);
  pca.setPWMFreq(50);
  delay(10);
  for (int ch = 0; ch < 16; ch++) pca.setPWM(ch, 0, 4096);   // all outputs off
}

// Goes to the grab home: tucked in, gripper level (base stays where it is).
static bool goGrabHome() {
  float us[3];
  if (!armPulses(HOME_X, HOME_Z, us)) return false;
  easeArmTo(us, 1500);
  armX = HOME_X;
  armZ = HOME_Z;
  homed = true;
  return true;
}

// Moves the gripper in a straight line, keeping it level:
// dx = forward (+) / back (-), dz = up (+) / down (-), in cm.
// Also tilts the gripper to `pitchTo` along the way (default: level).
static bool translate(float dx, float dz, float pitchTo = 0) {
  if (!homed) return false;

  float speed = holding ? HOLD_SPEED_CM_S : SPEED_CM_S;
  int steps = max(1, (int)(sqrt(dx * dx + dz * dz) / speed * 50));   // 20 ms steps
  float x0 = armX, z0 = armZ, p0 = armPitch;

  for (int s = 1; s <= steps; s++) {
    float x = x0 + dx * ease(s, steps);
    float z = z0 + dz * ease(s, steps);
    float p = p0 + (pitchTo - p0) * ease(s, steps);
    float us[3];
    if (!armPulses(x, z, us, p)) return false;  // stop if it can't reach

    // Lifting the bottle or pulling back: lead the shoulder so it keeps up.
    if (dx < 0 || (holding && dz > 0)) us[0] += SHOULDER_LEAD_DEG * SHOULDER_US_PER_DEG * sin(PI * s / steps);

    sendArm(us);
    armX = x;
    armZ = z;
    armPitch = p;
    delay(20);
  }
  return true;
}

// Opens (true) or closes (false) the gripper.
static void setGripper(bool open) {
  int to = open ? GRIPPER_OPEN_US : GRIPPER_CLOSED_US;
  int from = gripperUs ? gripperUs : to;

  for (int us = from; us != to; us += (to > from ? 16 : -16)) {
    if (abs(to - us) < 16) break;
    pca.writeMicroseconds(GRIPPER_CH, us);
    delay(20);
  }
  pca.writeMicroseconds(GRIPPER_CH, to);
  gripperUs = to;

  // Holding raises the elbow a little: ease onto the new pose.
  if (holding != !open) {
    holding = !open;
    float us[3];
    if (homed && armPulses(armX, armZ, us, armPitch)) easeArmTo(us, 300);
  }
}

// ---- Colour sensor --------------------------------------------------------

// How much of the light is blue: b / (r + g + b), averaged over a few
// readings. Goes up when the sensor sees the blue painter's tape.
static float blueShare(bool print) {
  uint16_t r, g, b, c;
  float sr = 0, sg = 0, sb = 0, sc = 0;
  tcs.getRawData(&r, &g, &b, &c);               // throw away: may be from while moving
  for (int i = 0; i < READS_PER_POINT; i++) {
    tcs.getRawData(&r, &g, &b, &c);
    sr += r; sg += g; sb += b; sc += c;
  }
  float total = sr + sg + sb;
  float share = total > 0 ? sb / total : 0;

  if (print) {
    int n = READS_PER_POINT;
    Serial.print("  RGBC "); Serial.print(sr / n, 0); Serial.print(" ");
    Serial.print(sg / n, 0); Serial.print(" "); Serial.print(sb / n, 0); Serial.print(" ");
    Serial.print(sc / n, 0); Serial.print("  blue share "); Serial.print(share, 3);
    if (sc / n > 40000) Serial.print("  SATURATED - too close/bright");
    else if (sc / n < 300) Serial.print("  very dark - too far?");
    Serial.println();
  }
  return share;
}

// Middle value of a list (the scan's "typical" reading).
static float median(const float v[], int n) {
  float s[SCAN_POINTS];
  for (int i = 0; i < n; i++) {                 // insertion sort into s
    int j = i;
    while (j > 0 && s[j - 1] > v[i]) { s[j] = s[j - 1]; j--; }
    s[j] = v[i];
  }
  return s[n / 2];
}

// Turns the base from +SCAN_DEG to -SCAN_DEG reading the sensor, then
// works out the middle of the blue patch. Returns false if no blue.
static bool scanForBlue(float &centreDeg) {
  const int N = SCAN_POINTS;
  float angle[N], share[N];

  // More sensitive for the scan (Sensors.ino uses 50 ms / 4x).
  tcs.setIntegrationTime(TCS34725_INTEGRATIONTIME_101MS);
  tcs.setGain(TCS34725_GAIN_16X);

  turnBase(SCAN_DEG);
  for (int i = 0; i < N; i++) {
    angle[i] = SCAN_DEG - i * SCAN_STEP_DEG;
    turnBase(angle[i]);
    Serial.print(angle[i], 0); Serial.print(" deg");
    share[i] = blueShare(true);
  }

  tcs.setIntegrationTime(TCS34725_INTEGRATIONTIME_50MS);   // back to Sensors.ino's settings
  tcs.setGain(TCS34725_GAIN_4X);

  // Strongest blue reading, compared with the typical (median) reading.
  int peak = 0;
  for (int i = 1; i < N; i++) if (share[i] > share[peak]) peak = i;
  float typical = median(share, N);
  float rise = share[peak] / typical - 1;

  Serial.print("Typical blue share "); Serial.print(typical, 3);
  Serial.print(", peak "); Serial.print(share[peak], 3);
  Serial.print(" at "); Serial.print(angle[peak], 0);
  Serial.print(" deg (+"); Serial.print(rise * 100, 0); Serial.println("%)");
  if (rise < BLUE_MIN_RISE) return false;

  // The blue patch is everything around the peak that is at least half way
  // from typical to the peak. Its middle is where the cylinder is.
  float half = (typical + share[peak]) / 2;
  int first = peak, last = peak;
  while (first > 0 && share[first - 1] >= half) first--;
  while (last < N - 1 && share[last + 1] >= half) last++;
  centreDeg = (angle[first] + angle[last]) / 2;
  return true;
}

// ---- Exposed functions (see arm_grab.h) -----------------------------------

void armBegin() {
  armBeginDriver();
}

bool armStart() {
  bool ok;
  float us[3];
  if (homed) ok = translate(START_X - armX, START_Z - armZ, START_PITCH);
  else if ((ok = armPulses(START_X, START_Z, us, START_PITCH))) {   // first move after power up
    easeArmTo(us, 1500);
    armX = START_X;
    armZ = START_Z;
    armPitch = START_PITCH;
    homed = true;
  }
  if (!ok) { Serial.println("Arm: can't reach start pose"); return false; }
  turnBase(START_BASE_DEG);
  if (gripperUs == 0) setGripper(true);         // first time only
  return true;
}

bool armHome() {
  bool ok = homed ? translate(HOME_X - armX, HOME_Z - armZ) : goGrabHome();
  if (!ok) { Serial.println("Arm: can't reach home"); return false; }
  turnBase(0);
  if (gripperUs == 0) setGripper(true);         // first time only
  return true;
}

void armOpenGripper() {
  setGripper(true);
}

// Home -> down to scan height -> scan -> point at blue -> rise -> reach in ->
// close -> lift -> pull back.
bool armPickUpBlue() {
  if (!colourSensorReady) { Serial.println("Arm: no colour sensor"); return false; }

  if (!armHome()) return false;
  setGripper(true);

  Serial.println("Arm: scanning");
  if (!translate(SCAN_X - HOME_X, SCAN_Z - HOME_Z)) { Serial.println("Arm: can't reach"); return false; }

  float target;
  if (!scanForBlue(target)) {
    Serial.println("Arm: no blue found");
    turnBase(0);
    translate(HOME_X - SCAN_X, HOME_Z - SCAN_Z);
    return false;
  }
  Serial.print("Arm: blue at "); Serial.print(target, 1); Serial.println(" deg");
  turnBase(target + SENSOR_OFFSET_DEG);
  delay(300);

  Serial.println("Arm: picking up");
  if (!translate(0, GRAB_Z - SCAN_Z) ||         // rise to grab height
      !translate(GRAB_X - SCAN_X, 0)) {         // reach in
    Serial.println("Arm: can't reach"); return false;
  }
  setGripper(false);
  if (!translate(0, PICKUP_LIFT) ||             // lift straight up
      !translate(CARRY_X - GRAB_X, CARRY_Z - armZ)) {   // pull back and up to carry
    Serial.println("Arm: can't reach"); return false;
  }
  turnBase(0);                                  // carry it straight ahead
  Serial.println("Arm: done");
  return true;
}

// Puts the bottle down: carries it forward to PLACE_X, lowers it to the height
// it was picked up at (so its bottom is back on the ground), lets go, lifts
// away and goes home.
bool armPlaceDown() {
  if (!homed) return false;
  turnBase(0);
  Serial.println("Arm: placing");
  if (!translate(PLACE_X - armX, 0) ||          // forward, still carried high
      !translate(0, GRAB_Z - armZ)) {           // lower it to the ground
    Serial.println("Arm: can't reach"); return false;
  }
  delay(300);
  setGripper(true);
  delay(300);
  translate(0, 4);                              // lift clear of the bottle
  translate(HOME_X - armX, HOME_Z - armZ);      // back home
  Serial.println("Arm: placed");
  return true;
}
