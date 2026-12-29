// Robot arm: grab home + blue bottle pickup.
// Everything else about the arm is private to arm_grab.cpp.
//
// Uses the colour sensor set up in Sensors.ino (tcs, colourSensorReady),
// so call sensorsBegin() before armPickUpBlue().

#ifndef ARM_GRAB_H
#define ARM_GRAB_H

void armBegin();         // start the servo driver (all servos limp). Call once in setup().
bool armStart();         // start pose: 8 cm lower than home, gripper tilted 10 deg down,
                         // base facing forward.
bool armHome();          // go to grab home: base forward, gripper level, tucked in.
                         // Opens the gripper only the first time (won't drop a bottle).
bool armPickUpBlue();   // scan 30 deg left/right for blue, grab it, lift and pull
                         // back. Returns false if no blue was found or it can't reach.
bool armPlaceDown();     // set the bottle down on the ground in front, let go, go home
void armOpenGripper();   // open the gripper (release the bottle)

#endif
