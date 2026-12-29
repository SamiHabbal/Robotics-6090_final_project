// =============================================================================
// RobotV2 settings. Everything you tune is in this file.
// Use the Serial Monitor test commands (see RobotV2.ino) to find the values.
// =============================================================================
#ifndef CONFIG_H
#define CONFIG_H

// ---- Pins (same wiring as the original Robot sketch) ------------------------
const int LEFT_EN  = 44, LEFT_IN1  = 29, LEFT_IN2  = 30;   // L293D, left motor
const int RIGHT_EN = 45, RIGHT_IN1 = 32, RIGHT_IN2 = 33;   // L293D, right motor
const bool REVERSE_LEFT = false, REVERSE_RIGHT = false;    // flip if a wheel runs backwards

// Ultrasonic sensors: one facing straight ahead, two angled 45 deg out to the
// front-left and front-right.
const int FRONT_TRIG = 5, FRONT_ECHO = 9;
const int RIGHT_TRIG = 6, RIGHT_ECHO = 10;
const int LEFT_TRIG  = 7, LEFT_ECHO  = 11;
const bool SWAP_SIDE_SENSORS = false;     // true if "sensors" shows left/right swapped
const float SIDE_SENSOR_ANGLE_DEG = 45;   // angle of the side sensors from straight ahead

const int SCAN_LIGHT_PIN = 13;            // NeoPixel strip (DIN) lighting the bottle scan
const int SCAN_LIGHT_LEDS = 4;
const int SCAN_LIGHT_BRIGHTNESS = 255;

const int COLOUR_LED_PIN = A4;            // TCS34725 LED (HIGH = on)
const int COLOUR_INT_PIN = A3;

// ---- Start ------------------------------------------------------------------
const bool AUTO_START = true;              // start the run by itself after power up
const unsigned long START_DELAY_MS = 3000; // ...after this long (send "stop" to cancel)

// ---- Driving speeds (PWM 0-255) ---------------------------------------------
const int DRIVE_PWM = 140;                 // normal wall-following speed
const int SLOW_PWM  = 120;                 // near a wall ahead / squeezing past one
const int TURN_PWM  = 170;                 // spin speed for 90/180 turns
const int RIGHT_TRIM = 8;                  // added to the right wheel so it drives straight
const int MIN_WHEEL_PWM = 110;             // a wheel below this stalls (raise if it stops
                                           // when steering, lower if it's still too fast)
const int ACCEL_STEP = 15;                 // max PWM change per update (smooth starts)
const int KICK_PWM = 255;                  // a stopped wheel gets this briefly to break
const unsigned long KICK_MS = 40;          // free of friction, then drops to its speed

// ---- Motion calibration (no encoders: time based, measure these!) -----------
const float MS_PER_CM  = 45.0;             // ms to drive 1 cm at DRIVE_PWM   ("fwd" test)
const unsigned long MS_PER_90 = 450;       // ms to spin 90 deg at TURN_PWM   ("r90"/"l90" test)
const unsigned long MS_PER_180 = 900;      // ms to spin 180 deg at TURN_PWM  ("u180" test)

// ---- Maze geometry (cm) -----------------------------------------------------
// Side distances below are SIDEWAYS distances to the wall (the code converts
// the 45 deg readings), as shown by the "sensors" command.
const float CELL_CM         = 52.0;        // corridor (50) + wall (2): one maze square
const float OPEN_ADVANCE_CM = 30.0;        // after an opening is seen, drive this far
                                           // before turning into it (the angled sensor
                                           // sees it early, ~1 wall-distance ahead)
const float SIDE_TARGET_CM = 17.0;         // sideways distance to a wall when centred
const float OPEN_CM        = 35.0;         // sideways reading above this = an opening
const float BOTH_WALLS_CM  = 30.0;         // both sides under this: centre between them
const float FRONT_TURN_CM  = 22.0;         // stop and turn when the front wall is this close
                                           // (the arm sticks out ahead of the front sensor)
const float TURN_CLEAR_CM  = 18.0;         // back up to at least this before spinning
const float FRONT_SLOW_CM  = 45.0;         // slow down when the front wall is this close
const float FRONT_STOP_CM  = 8.0;          // emergency stop distance (any move)
const int   WIGGLE_DEG     = 15;           // dead-end check also looks this far either side
const float DEAD_END_FRONT_CM = 26.0;      // after turning at a wall, a front reading
                                           // under this means a dead end (bottle / start)
const float SIDE_DANGER_CM = 6.0;          // closer than this to a side wall: back off

// ---- Sensor filtering ---------------------------------------------------------
const float MIN_STRAIGHT_CM = 35.0;        // drive this far after a turn before taking
                                           // a side opening (stops spinning in open areas)
const int OPEN_CONFIRM    = 3;             // "open" readings in a row before turning
const int NO_ECHO_CONFIRM = 3;             // a missing echo next to a wall is usually a
                                           // glancing miss: hold the last value this many times

// ---- Wall following (PD) ----------------------------------------------------
const float KP = 3.0;                      // PWM per cm of sideways error
const float KD = 0.6;                      // PWM per (cm/s) of error change
const int   MAX_STEER = 35;                // limit on the steering correction

// ---- Route --------------------------------------------------------------------
// Outbound follows the RIGHT wall; the way back replays the recorded turns
// in reverse. Each turn is counted (printed on Serial).
// The traffic light sits just before this turn on the way out (counting from 1).
// After it, red is no longer checked.
const int LIGHT_PASSED_AFTER_TURN = 5;
// The turn into the long bottle hallway. The next wall ahead after it is the
// bottle (no dead-end check needed). Check the "Turn N" lines on Serial.
const int BOTTLE_AFTER_TURN = 7;

// ---- Traffic light (sensor LED OFF, reads the lamp's coloured light) --------
const unsigned long LIGHT_CHECK_MS = 120;  // how often to read it while driving
const float LIGHT_MIN_CLEAR = 20;          // ignore readings darker than this
const float RED_MIN_SHARE   = 0.45;        // r/(r+g+b) at least this...
const float RED_OVER_GREEN  = 1.5;         // ...and r at least 1.5x g  -> red
const float GREEN_MIN_SHARE = 0.40;        // g/(r+g+b) at least this...
const float GREEN_OVER_RED  = 1.2;         // ...and g at least 1.2x r  -> green
const int   RED_CONFIRM   = 2;             // readings in a row to believe red
const int   GREEN_CONFIRM = 3;             // readings in a row to believe green

// ---- Bottle ---------------------------------------------------------------------
const float BOTTLE_STOP_CM = 15.0;         // front distance to the bottle before scanning
const int   PICKUP_TRIES   = 2;
const float BOTTLE_SHADOW_CM = 15.0;       // after the pickup, front readings all under
                                           // this = the sensor sees the carried bottle
const float PLACE_FRONT_CM = 28.0;         // back up to this far from the start wall
                                           // before putting the bottle down
const float RETURN_LEG_FRACTION = 0.5;     // way back: take a recorded side-opening turn
                                           // only after driving this much of that leg

// ---- Shared types (here so every tab can use them) ---------------------------
struct Distances { float front, left, right; };   // cm (sides: sideways), NO_ECHO_CM = open
const float NO_ECHO_CM = 999;
struct EchoFilter { float last; int misses; };    // see filterEcho() in Sensors.ino
enum LightColour { LIGHT_NONE, LIGHT_RED, LIGHT_GREEN };
enum Phase { WAITING, OUTBOUND, RETURNING, DONE };

#endif
