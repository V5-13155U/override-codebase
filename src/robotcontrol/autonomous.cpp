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

    // Initial backward movement + lift cascade simultaneously
    chassis.moveToPoint(0, -5, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });
    cascade.move_relative(600, 100);

    // Drop from fast clamp (-127) to hold power (-50) once closed, then immediately queue toggle turn
    pros::delay(250);
    clawgrab.move(-50);

    // Turn right 30 degrees, then drive forward to (0, -2) at full speed
    chassis.turnToHeading(30, 1500);
    chassis.moveToPoint(0, -2, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 127
    });
    chassis.waitUntilDone();

    // Max-speed forward push (127 power) into the toggle for 1 second, preserving live IMU angle
    lemlib::Pose saved_pose = chassis.getPose();
    left_motors.move(127);
    right_motors.move(127);
    pros::delay(1000);
    left_motors.brake();
    right_motors.brake();
    chassis.setPose(saved_pose.x, saved_pose.y, chassis.getPose().theta);

    // Wait until at least 900ms have passed since start, then zero & lock clawlift on the fly
    while (pros::millis() - claw_home_start < 900) {
        pros::delay(10);
    }
    clawlift.tare_position();
    clawlift.brake();

    // Drive backward to -15 and wait until fully settled before turning
    chassis.moveToPoint(0, -15, 3000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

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

    // Drive forward away from the obstacle to (-8, -15)
    chassis.moveToPoint(-8, -15, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Turn left from 90 degrees to 30 degrees
    chassis.turnToHeading(30, 2000);
    chassis.waitUntilDone();

    // Actively spin claw open to max (127), set clawlift to -200 deg, AND lift cascade 2 inches (~250 deg) while driving back
    clawgrab.move(127);
    clawlift.move_absolute(-200, 100);
    cascade.move_relative(250, 100);

    // First part of the reverse drive at normal speed (clawgrab stays actively spinning open at 127)
    chassis.moveToPoint(-17.3, -28.5, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 25
    });
    chassis.waitUntilDone();

    // Final stretch slow (.maxSpeed = 25) driving to (-21.37, -34.77) while clawgrab stays at 127
    chassis.moveToPoint(-21.37, -34.77, 3500, {
        .forwards = false,
        .maxSpeed = 25,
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

    // Keep wheels spinning backward (-75) against the goal while dropping cascade and scoring
    left_motors.move(-75);
    right_motors.move(-75);

    // Drop cascade 200 degrees before scoring, then release claw
    cascade.move_relative(-200, 100);
    pros::delay(250);

    clawgrab.brake();
    pros::delay(300);
    clawgrab.move(127);
    pros::delay(300);

    // Keep clawgrab actively open (127) through the next drive, turn, and reverse pickup
    // 1. Drive forward from (-21.5, -23.70) to (-21.37, -34.77)
    chassis.moveToPoint(-21.37, -34.77, 2500, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 2. Turn left from 168 degrees to 120 degrees
    chassis.turnToHeading(120, 2000);
    chassis.waitUntilDone();

    // 3. First part of reverse drive toward (-40.38, -19.69) at normal speed (clawgrab stays at 127)
    chassis.moveToPoint(-36.4, -22.8, 2500, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 25
    });
    chassis.waitUntilDone();

    // 4. Final ~5 inches super slow (.maxSpeed = 25) onto (-40.38, -19.69) while clawgrab stays at 127
    chassis.moveToPoint(-40.38, -19.69, 3500, {
        .forwards = false,
        .maxSpeed = 25,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 5. Clamp claw shut fast (-127) and hold (-50) once arrived
    clawgrab.move(-127);
    pros::delay(250);
    clawgrab.move(-50);
}
