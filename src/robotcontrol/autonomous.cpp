#include "main.h"

void autonomous() {
    chassis.setPose(0, 0, 0);

    // Set all motors to HOLD
    left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    clawgrab.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    intake.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    cascade.tare_position_all();

    // Fast clamp shut (-127) & start auto-homing clawlift WHILE the robot starts driving
    clawgrab.move(-127);
    clawlift.move(30);
    uint32_t claw_home_start = pros::millis();

    // Initial backward movement to -4 (shortened from -5) + lift cascade simultaneously
    chassis.moveToPoint(0, -4, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });
    cascade.move_relative(600, 100);

    // Drop from fast clamp (-127) to hold power (-50) once closed
    pros::delay(250);
    clawgrab.move(-50);
    pros::delay(250);

    // Forward to -2
    chassis.moveToPoint(0, -2, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 127
    });

    // Backward to -4 (shortened from -5)
    chassis.moveToPoint(0, -4, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });

    // Forward to -2
    chassis.moveToPoint(0, -2, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 127
    });

    // Wait until at least 900ms have passed since start, then zero & lock clawlift on the fly
    while (pros::millis() - claw_home_start < 900) {
        pros::delay(10);
    }
    clawlift.tare_position();
    clawlift.brake();

    // Rolling transition into 90-degree turn (self-corrected by the drive to (-15, -15))
    chassis.moveToPoint(0, -15, 3000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 40,
        .earlyExitRange = 1.5
    });

    // Turn right 90 degrees
    chassis.turnToHeading(90, 2000);

    // Lower cascade (-700 deg) and move clawlift to -90 deg WHILE driving to (-15, -15)
    cascade.move_relative(-700, 100);
    clawlift.move_absolute(-90, 100);

    chassis.moveToPoint(-15, -15, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 40
    });
    chassis.waitUntilDone();

    // Stronger continuous backward push (-75) to overcome floor friction against the obstacle
    left_motors.move(-75);
    right_motors.move(-75);

    pros::delay(300);

    // Stop clamping first, then open slowly at 50 RPM (full torque, slow speed)
    clawgrab.brake();
    pros::delay(50);
    clawgrab.move_relative(250, 50);
    pros::delay(850);
    clawgrab.brake();

    // Rolling clearance drive to (-8, -15), followed by a full precision stop on the 30-degree turn
    chassis.moveToPoint(-8, -15, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 40,
        .earlyExitRange = 1.5
    });

    // Turn left from 90 degrees to 30 degrees (precision stop)
    chassis.turnToHeading(30, 2000);
    chassis.waitUntilDone();

    // Actively spin claw open to max (127), set clawlift to -200 deg, AND lift cascade 2 inches (~250 deg) while driving back
    clawgrab.move(127);
    clawlift.move_absolute(-200, 100);
    cascade.move_relative(250, 100);

    // Stage 1: Full-speed approach to 3 inches short of target (-19.87, -32.17) and active brake to kill momentum
    chassis.moveToPoint(-19.87, -32.17, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Stage 2: Short, gentle final dock (last 3 inches at .maxSpeed = 35) onto (-21.37, -34.77)
    chassis.moveToPoint(-21.37, -34.77, 2000, {
        .forwards = false,
        .maxSpeed = 35,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Clamp claw shut fast (-127) and hold (-50) once arrived
    clawgrab.move(-127);
    pros::delay(250);
    clawgrab.move(-50);

    // Lift cascade up 3 inches (~350 deg) WHILE turning right to 168 degrees
    cascade.move_relative(350, 100);
    chassis.turnToHeading(168, 2000);
    chassis.waitUntilDone();

    // Lift cascade up 1200 deg AND raise clawlift up (200 deg) WHILE driving backward to (-21.5, -23.70)
    cascade.move_relative(1200, 100);
    clawlift.move_absolute(200, 100);

    chassis.moveToPoint(-21.5, -23.70, 3000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Drop cascade 400 degrees right before scoring, then open claw to release
    cascade.move_relative(-400, 100);
    pros::delay(400);

    clawgrab.brake();
    pros::delay(300);
    clawgrab.move(127);
    pros::delay(300);

    // Keep clawgrab actively open (127) through the next drive, turn, and reverse pickup
    // 1. Rebound 5 inches straight forward along 168 deg to (-20.46, -28.59) with rolling exit (keeps 168 deg angle)
    chassis.moveToPoint(-20.46, -28.59, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 40,
        .earlyExitRange = 1.5
    });

    // 2. Turn left from 168 degrees directly toward (-40.38, -19.69) (~114 deg) with full precision stop
    chassis.turnToHeading(114, 2000);
    chassis.waitUntilDone();

    // 3. Stage 1: Full-speed approach to 3 inches short of target (-38.03, -21.55) and active brake to kill momentum
    chassis.moveToPoint(-38.03, -21.55, 2500, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 4. Stage 2: Short, gentle final dock (last 3 inches at .maxSpeed = 35) onto (-40.38, -19.69)
    chassis.moveToPoint(-40.38, -19.69, 2000, {
        .forwards = false,
        .maxSpeed = 35,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 5. Clamp claw shut fast (-127) and hold (-50) once arrived
    clawgrab.move(-127);
    pros::delay(250);
    clawgrab.move(-50);
}
