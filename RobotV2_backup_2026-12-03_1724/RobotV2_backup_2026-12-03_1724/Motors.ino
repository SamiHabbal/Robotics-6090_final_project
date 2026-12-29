// =============================================================================
// Motors: L293D, two drive wheels. Speeds are -255 (back) .. 255 (forward).
// =============================================================================

int curLeft = 0, curRight = 0;          // last speeds sent (before trim)

void motorsBegin() {
  pinMode(LEFT_EN, OUTPUT);  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_EN, OUTPUT); pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  stopMotors();
}

void setWheel(int en, int in1, int in2, int speed, bool reversed) {
  speed = constrain(speed, -255, 255);
  if (reversed) speed = -speed;
  digitalWrite(in1, speed > 0 ? HIGH : LOW);
  digitalWrite(in2, speed < 0 ? HIGH : LOW);
  analogWrite(en, abs(speed));
}

// Sets both wheels right away. RIGHT_TRIM is added to the right wheel so equal
// commands drive straight.
void driveNow(int left, int right) {
  // Kick: a wheel starting from stopped gets full power for a moment.
  bool kickL = curLeft == 0 && left != 0, kickR = curRight == 0 && right != 0;
  if (kickL || kickR) {
    int kl = kickL ? (left > 0 ? KICK_PWM : -KICK_PWM) : curLeft;
    int kr = kickR ? (right > 0 ? KICK_PWM : -KICK_PWM) : curRight;
    setWheel(LEFT_EN,  LEFT_IN1,  LEFT_IN2,  kl, REVERSE_LEFT);
    setWheel(RIGHT_EN, RIGHT_IN1, RIGHT_IN2, kr, REVERSE_RIGHT);
    delay(KICK_MS);
  }

  curLeft = left;
  curRight = right;
  if (right > 0) right += RIGHT_TRIM;
  else if (right < 0) right -= RIGHT_TRIM;
  setWheel(LEFT_EN,  LEFT_IN1,  LEFT_IN2,  left,  REVERSE_LEFT);
  setWheel(RIGHT_EN, RIGHT_IN1, RIGHT_IN2, right, REVERSE_RIGHT);
}

// One wheel's next speed: steps at most ACCEL_STEP toward the target, but
// never sits in the stall zone below MIN_WHEEL_PWM (jumps straight to it).
int rampTo(int cur, int target) {
  if (target == 0) return 0;
  if (cur == 0 || (cur > 0) != (target > 0)) cur = target > 0 ? MIN_WHEEL_PWM : -MIN_WHEEL_PWM;
  int next = cur + constrain(target - cur, -ACCEL_STEP, ACCEL_STEP);
  return next;
}

// Same as driveNow, but smooth: speed changes are spread over a few updates
// (no wheel spin / jerky swerves).
void drive(int left, int right) {
  driveNow(rampTo(curLeft, left), rampTo(curRight, right));
}

void stopMotors() {
  driveNow(0, 0);
}

// Spins on the spot: deg > 0 = right, deg < 0 = left (90 or 180).
void spin(int deg) {
  unsigned long ms = (abs(deg) >= 180) ? MS_PER_180 : MS_PER_90 * abs(deg) / 90;
  stopMotors();
  delay(150);                                   // fully stopped = same turn every time
  if (deg > 0) driveNow(TURN_PWM, -TURN_PWM);
  else         driveNow(-TURN_PWM, TURN_PWM);
  delay(ms);
  stopMotors();
  delay(200);                                   // settle before measuring again
}

// Too close to something: stop, back up a little and turn away from the
// closer side wall.
void escape(const Distances &d) {
  stopMotors();
  Serial.print("Too close, backing off: "); printDistances(d);
  delay(100);
  driveNow(-SLOW_PWM, -SLOW_PWM);
  delay(300);
  if (d.left < d.right) driveNow(SLOW_PWM, -SLOW_PWM);   // wall on the left: turn right
  else                  driveNow(-SLOW_PWM, SLOW_PWM);
  delay(150);
  stopMotors();
  delay(100);
}

bool tooClose(const Distances &d) {
  return d.front <= FRONT_STOP_CM || d.left < SIDE_DANGER_CM || d.right < SIDE_DANGER_CM;
}

// Drives forward about `cm`, steering along any walls it can see. Uses the
// front sensor to measure the distance when there's a wall ahead, otherwise
// MS_PER_CM timing. Backs off and returns false if it gets too close to
// something. Keeps checking the traffic light while moving.
bool driveForward(float cm, bool followRight) {
  Distances d = readDistances();
  bool useFront = d.front < 150 && d.front - cm > FRONT_STOP_CM;
  float targetFront = d.front - cm;
  unsigned long timeLimit = (unsigned long)(cm * MS_PER_CM);
  if (useFront) timeLimit = timeLimit * 3 / 2;  // front sensor decides; time is a backup

  unsigned long t0 = millis();
  while (millis() - t0 < timeLimit) {
    if (tooClose(d)) { escape(d); return false; }
    if (useFront && d.front <= targetFront) break;

    int steer = wallSteer(d, followRight);
    drive(max(MIN_WHEEL_PWM, DRIVE_PWM - steer), max(MIN_WHEEL_PWM, DRIVE_PWM + steer));

    unsigned long w = millis();
    if (!checkTrafficLight()) t0 += millis() - w;   // waited at a red: don't count that time
    d = readDistances();
  }
  stopMotors();
  return true;
}

// Creeps forward/back until the front reading is about `cm` (for the bottle).
void approachFront(float cm) {
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    float front = readFront();
    if (front == NO_ECHO_CM) break;
    float err = front - cm;
    if (fabs(err) < 1.5) break;
    int pwm = err > 0 ? MIN_WHEEL_PWM : -MIN_WHEEL_PWM;
    driveNow(pwm, pwm);
    delay(40);
  }
  stopMotors();
}
