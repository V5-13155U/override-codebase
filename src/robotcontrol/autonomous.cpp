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

    // Initial backward movement + lift cascade simultaneously (100% speed)
    chassis.moveToPoint(0, -5, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });
    cascade.move_relative(600, 100);

    // Drop from fast clamp (-127) to hold power (-50) once closed
    pros::delay(250);
    clawgrab.move(-50);
    pros::delay(250);

    // Forward to -2 (100% speed)
    chassis.moveToPoint(0, -2, 2000, {
        .forwards = true,
        .maxSpeed = 127,
        .minSpeed = 127
    });

    // Backward to -5 (100% speed)
    chassis.moveToPoint(0, -5, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });

    // Forward to -2 (100% speed)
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

    // --- 50% SPEED (64) BEGINS HERE ---

    // Drive backward to -15 (50% speed)
    chassis.moveToPoint(0, -15, 3000, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 0
    });

    // Turn right 90 degrees (50% speed)
    chassis.turnToHeading(90, 2000, {
        .maxSpeed = 64
    });

    // Lower cascade (-700 deg) and move clawlift to -90 deg WHILE driving to (-15, -15) (50% speed)
    cascade.move_relative(-700, 100);
    clawlift.move_absolute(-90, 100);

    chassis.moveToPoint(-15, -15, 2000, {
        .forwards = false,
        .maxSpeed = 64,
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

    // Drive forward away from the obstacle to (-8, -15) (50% speed)
    chassis.moveToPoint(-8, -15, 2000, {
        .forwards = true,
        .maxSpeed = 64,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Turn left from 90 degrees to 30 degrees (50% speed)
    chassis.turnToHeading(30, 2000, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // Actively spin claw open to max (127), set clawlift to -200 deg, AND lift cascade 2 inches (~250 deg) while driving back
    clawgrab.move(127);
    clawlift.move_absolute(-200, 100);
    cascade.move_relative(250, 100);

    // First part of the reverse drive at 50% speed (clawgrab stays actively spinning open at 127)
    chassis.moveToPoint(-17.3, -28.5, 2500, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 25
    });
    chassis.waitUntilDone();

    // Final stretch intentional slow (.maxSpeed = 25) driving to (-21.37, -34.77) while clawgrab stays at 127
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

    // Lift cascade up 3 inches (~350 deg) WHILE turning right to 168 degrees (50% speed)
    cascade.move_relative(350, 100);
    chassis.turnToHeading(168, 2500, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // Lift cascade up 1200 deg AND raise clawlift up (200 deg) WHILE driving backward to (-21.5, -23.70) (50% speed)
    cascade.move_relative(1200, 100);
    clawlift.move_absolute(200, 100);

    chassis.moveToPoint(-21.5, -23.70, 3000, {
        .forwards = false,
        .maxSpeed = 64,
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
    // 1. Drive forward from (-21.5, -23.70) to (-21.37, -34.77) (50% speed)
    chassis.moveToPoint(-21.37, -34.77, 3000, {
        .forwards = true,
        .maxSpeed = 64,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 2. Turn left from 168 degrees to 120 degrees (50% speed)
    chassis.turnToHeading(120, 2000, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // Return cascade (250 deg) and clawlift (-200 deg) to exact earlier pin pickup position WHILE driving back
    cascade.move_absolute(250, 100);
    clawlift.move_absolute(-200, 100);

    // 3. First part of reverse drive toward (-40.38, -19.69) at 50% speed (clawgrab stays at 127)
    chassis.moveToPoint(-36.4, -22.8, 3000, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 25
    });
    chassis.waitUntilDone();

    // 4. Final ~5 inches intentional super slow (.maxSpeed = 25) onto (-40.38, -19.69) while clawgrab stays at 127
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
