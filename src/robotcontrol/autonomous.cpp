#include "main.h"
#include "pros/rtos.hpp"
#include <cstdlib>

// ==========================================
// TUNE THESE: field spots (inches) and claw heights (motor ticks)
// Measure them: push the robot by hand to each spot and read X/Y
// off the brain screen (your telemetry prints it) or in MotionView.
// ==========================================
const double GOAL_X = -16;          // red goal (where preload scores)
const double GOAL_Y = -13;
const double PIN_X  = 10;           // standing yellow-top pin in the field  (TUNE)
const double PIN_Y  = -30;          //                                        (TUNE)
const double PARK_X = 0;            // park spot                              (TUNE)
const double PARK_Y = 0;            //                                        (TUNE)

const double CLAW_DOWN   = -400;               // claw at floor to grab a pin
const double CLAW_LAYER1 = (2.3 * 360) + 100;  // height for preload (already tuned)
const double CLAW_LAYER2 = CLAW_LAYER1 + 250;  // one pin higher for the stack   (TUNE)
const double CLAW_CARRY  = 300;                // safe height while driving       (TUNE)

void autonomous() {
    // Keep track of where the lifts should hold their positions against gravity
    double banshee_hold_position = bansheelift.get_position();
    double cascade_hold_position = cascade.get_position();

    chassis.setPose(0, 0, 0);
    mv_log("Auton start");

    // Start spinning the claw in continuously for the entire beginning portion
    bansheespin.move(127);

    // ==========================================
    // OPENING SEQUENCE
    // ==========================================
    mv_log("Opening sequence");
    // 1. Move cascade up 2 inches (approx 2 * 360 ticks)
    cascade.move_absolute(2.0 * 360, 100);
    cascade_hold_position = 2.0 * 360;
    pros::delay(600);

    // 2. Move claw to 800
    bansheelift.move_absolute(800, 100);
    banshee_hold_position = 800;
    pros::delay(600);

    // 3. Move cascade back down 2 inches (back to 0)
    cascade.move_absolute(0, 100);
    cascade_hold_position = 0;
    pros::delay(600);

    // 4. Move claw as low as it goes (-400)
    bansheelift.move_absolute(CLAW_DOWN, 100);
    banshee_hold_position = CLAW_DOWN;
    pros::delay(600);
    // ==========================================

    // quickly stop drivetrain so quick-release mech falls down
    mv_log("Quick-release drop");
    chassis.moveToPoint(0, -7, 1000, {.forwards = false, .minSpeed = 127});
    chassis.moveToPoint(0, -6, 1000, {.minSpeed = 127});
    pros::delay(500);

    // ==========================================
    // SWITCH TOGGLING (RAMMING AT MAX SPEED)
    // ==========================================
    mv_log("Switch toggling");
    chassis.moveToPoint(0, 2, 600, {.maxSpeed = 127});
    chassis.moveToPoint(0, -10, 600, {.forwards = false, .maxSpeed = 127, .minSpeed = 127});
    chassis.moveToPoint(0, 2, 600, {.maxSpeed = 127});
    // ==========================================

    // ==========================================
    // STEP 1: SCORE PRELOAD ON THE RED GOAL
    // ==========================================
    mv_log("Scoring preload");
    bansheespin.move(0);

    chassis.moveToPoint(0, -14.5, 1000, {.forwards = false});
    chassis.turnToHeading(90, 1000, {}, true);

    // Claw raised 100 ticks higher than before for scoring preload
    bansheelift.move_absolute(CLAW_LAYER1, 100);
    banshee_hold_position = CLAW_LAYER1;

    chassis.moveToPoint(GOAL_X, GOAL_Y, 2000, {.forwards = false});
    pros::delay(1000);
    bansheespin.move(-60);   // release pin onto goal
    pros::delay(1000);
    bansheespin.move(0);
    cascade.move_absolute(2 * 360, 100);
    cascade_hold_position = 2 * 360;
    pros::delay(500);

    // back off the goal
    chassis.moveToPoint(1, -13, 2000, {}, true);
    chassis.turnToHeading(60, 1000);

    // ==========================================
    // STEP 2: GRAB THE YELLOW-TOP PIN IN THE FIELD
    // ==========================================
    mv_log("Grab field pin");
    cascade.move_absolute(0, 100);
    cascade_hold_position = 0;
    bansheelift.move_absolute(CLAW_DOWN, 100);   // claw to floor
    banshee_hold_position = CLAW_DOWN;
    bansheespin.move(127);                       // rollers in

    // claw is on the back (you score backwards), so drive backwards into the pin
    chassis.turnToPoint(PIN_X, PIN_Y, 1000, {.forwards = false});
    chassis.moveToPoint(PIN_X, PIN_Y, 2000, {.forwards = false, .maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(400);                            // let the rollers pull it in
    bansheespin.move(20);                        // light hold so it doesn't slip

    bansheelift.move_absolute(CLAW_CARRY, 100);  // lift a bit before driving
    banshee_hold_position = CLAW_CARRY;

    // ==========================================
    // STEP 3: STACK IT ON THE RED GOAL (2-PIN STACK)
    // ==========================================
    mv_log("Stacking 2nd pin");
    chassis.moveToPoint(1, -13, 2000);           // same lineup spot as the preload
    chassis.turnToHeading(90, 1000, {}, true);

    bansheelift.move_absolute(CLAW_LAYER2, 100); // one layer higher than the preload
    banshee_hold_position = CLAW_LAYER2;
    cascade.move_absolute(2 * 360, 100);
    cascade_hold_position = 2 * 360;

    chassis.moveToPoint(GOAL_X, GOAL_Y, 2000, {.forwards = false, .maxSpeed = 70});
    chassis.waitUntilDone();
    pros::delay(500);
    bansheespin.move(-60);                       // release on top of the preload
    pros::delay(1000);
    bansheespin.move(0);

    // ==========================================
    // STEP 4: BACK OFF AND PARK
    // ==========================================
    mv_log("Parking");
    chassis.moveToPoint(1, -13, 1500);           // pull straight off the stack first
    bansheelift.move_absolute(CLAW_CARRY, 100);
    banshee_hold_position = CLAW_CARRY;
    cascade.move_absolute(0, 100);
    cascade_hold_position = 0;

    chassis.moveToPoint(PARK_X, PARK_Y, 2000);
    chassis.waitUntilDone();
    mv_log("Auton done");
}