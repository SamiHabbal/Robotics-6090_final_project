// =============================================================================
// Sensors: three ultrasonic distance sensors + TCS34725 colour sensor
// =============================================================================

// Colour sensor. Named `tcs` / `colourSensorReady` because arm_grab.cpp uses them.
// 16x gain: the traffic light is read with the sensor LED off (lamp light only).
Adafruit_TCS34725 tcs(TCS34725_INTEGRATIONTIME_50MS, TCS34725_GAIN_16X);
bool colourSensorReady = false;

void sensorsBegin() {
  pinMode(FRONT_TRIG, OUTPUT); pinMode(FRONT_ECHO, INPUT);
  pinMode(RIGHT_TRIG, OUTPUT); pinMode(RIGHT_ECHO, INPUT);
  pinMode(LEFT_TRIG,  OUTPUT); pinMode(LEFT_ECHO,  INPUT);
  digitalWrite(FRONT_TRIG, LOW);
  digitalWrite(RIGHT_TRIG, LOW);
  digitalWrite(LEFT_TRIG,  LOW);

  pinMode(COLOUR_LED_PIN, OUTPUT);
  pinMode(COLOUR_INT_PIN, INPUT_PULLUP);
  colourLED(false);                       // off: we want the traffic light's colour,
                                          // not the LED reflecting off the walls
  colourSensorReady = tcs.begin();
  Serial.println(colourSensorReady ? "Colour sensor ready" : "Colour sensor NOT found");
}

void colourLED(bool on) {
  digitalWrite(COLOUR_LED_PIN, on ? HIGH : LOW);
}

// ---- Ultrasonic ---------------------------------------------------------------

// One reading in cm. No echo within ~2 m = NO_ECHO_CM (treated as open space).
float readUltrasonic(int trig, int echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long us = pulseIn(echo, HIGH, 12000);   // 12 ms = about 2 m
  if (us == 0) return NO_ECHO_CM;
  return us * 0.0343 / 2.0;
}

// Hides short echo dropouts: an angled sensor next to a wall sometimes gets no
// echo back (the sound glances off). If the last reading was close, keep it for
// up to NO_ECHO_CONFIRM misses before believing the space is really open.
float filterEcho(EchoFilter &f, float cm, float closeLimit) {
  if (cm != NO_ECHO_CM) { f.last = cm; f.misses = 0; return cm; }
  f.misses++;
  if (f.last < closeLimit && f.misses < NO_ECHO_CONFIRM) return f.last;
  f.last = NO_ECHO_CM;
  return NO_ECHO_CM;
}

// Front sensor. Readings closer than frontIgnoreBelow are the carried bottle
// hanging in front of the sensor, not a wall: reported as nothing in range.
float readFront() {
  float cm = readUltrasonic(FRONT_TRIG, FRONT_ECHO);
  if (cm < frontIgnoreBelow) return NO_ECHO_CM;
  return cm;
}

// All three sensors, one after another, with a gap so they don't hear each
// other's echoes. Side readings are converted from the 45 deg slant distance
// to the sideways distance to the wall. Takes about 25-60 ms.
Distances readDistances() {
  static EchoFilter fFront = { NO_ECHO_CM, 0 }, fLeft = { NO_ECHO_CM, 0 }, fRight = { NO_ECHO_CM, 0 };
  const float toSideways = cos(radians(SIDE_SENSOR_ANGLE_DEG));

  float front = readFront();
  delay(8);
  float a = readUltrasonic(LEFT_TRIG, LEFT_ECHO);
  delay(8);
  float b = readUltrasonic(RIGHT_TRIG, RIGHT_ECHO);
  delay(8);
  float left  = SWAP_SIDE_SENSORS ? b : a;
  float right = SWAP_SIDE_SENSORS ? a : b;
  if (left  != NO_ECHO_CM) left  *= toSideways;
  if (right != NO_ECHO_CM) right *= toSideways;

  Distances d;
  d.front = filterEcho(fFront, front, FRONT_SLOW_CM);
  d.left  = filterEcho(fLeft,  left,  OPEN_CM);
  d.right = filterEcho(fRight, right, OPEN_CM);
  return d;
}

void printDistances(const Distances &d) {
  Serial.print("F "); Serial.print(d.front, 1);
  Serial.print("  L "); Serial.print(d.left, 1);
  Serial.print("  R "); Serial.print(d.right, 1);
  Serial.println("   (sides = sideways distance to the wall)");
}

// ---- Traffic light ------------------------------------------------------------

// Reads the latest colour values without waiting (the sensor measures all the
// time; this just fetches the last result) and decides red / green / neither.
LightColour readLight(bool print) {
  if (!colourSensorReady) return LIGHT_NONE;

  float c = tcs.read16(TCS34725_CDATAL);
  float r = tcs.read16(TCS34725_RDATAL);
  float g = tcs.read16(TCS34725_GDATAL);
  float b = tcs.read16(TCS34725_BDATAL);
  float total = r + g + b;

  LightColour result = LIGHT_NONE;
  if (c >= LIGHT_MIN_CLEAR && total > 0) {
    if (r / total >= RED_MIN_SHARE && r >= RED_OVER_GREEN * g) result = LIGHT_RED;
    else if (g / total >= GREEN_MIN_SHARE && g >= GREEN_OVER_RED * r) result = LIGHT_GREEN;
  }

  if (print) {
    Serial.print("RGBC "); Serial.print(r, 0); Serial.print(" "); Serial.print(g, 0);
    Serial.print(" "); Serial.print(b, 0); Serial.print(" "); Serial.print(c, 0);
    if (total > 0) {
      Serial.print("  share r "); Serial.print(r / total, 2);
      Serial.print(" g "); Serial.print(g / total, 2);
    }
    Serial.println(result == LIGHT_RED ? "  -> RED" : result == LIGHT_GREEN ? "  -> GREEN" : "  -> none");
  }
  return result;
}

// ---- Scan light (NeoPixel strip) -------------------------------------------------
// White light on the bottle while the arm scans for the blue tape.
// Library: "Adafruit NeoPixel" (Library Manager).

Adafruit_NeoPixel scanStrip(SCAN_LIGHT_LEDS, SCAN_LIGHT_PIN, NEO_GRB + NEO_KHZ800);

void scanLightBegin() {
  scanStrip.begin();
  scanStrip.setBrightness(SCAN_LIGHT_BRIGHTNESS);
  scanStrip.show();                             // all off
}

void scanLight(bool on) {
  uint32_t colour = on ? scanStrip.gamma32(0xFFFFFF) : 0;
  for (int i = 0; i < SCAN_LIGHT_LEDS; i++) scanStrip.setPixelColor(i, colour);
  scanStrip.show();
}
