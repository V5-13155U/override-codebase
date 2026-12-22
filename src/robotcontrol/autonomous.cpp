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

    // Close claw (-127) and start auto-homing clawlift while driving
    clawgrab.move(-127);
    clawlift.move(30);
    uint32_t claw_home_start = pros::millis();

    // Initial backward movement + lift cascade to absolute 600 simultaneously (100% speed)
    chassis.moveToPoint(0, -5, 2000, {
        .forwards = false,
        .maxSpeed = 127,
        .minSpeed = 127
    });
    cascade.move_absolute(600, 100);

    // Drop from initial close (-127) to hold power (-50) once closed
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

    // Wait until at least 900ms have passed since start, then zero & lock clawlift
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

    // Turn left 90 degrees (mirrored from 90 -> 270) (50% speed)
    chassis.turnToHeading(270, 2000, {
        .maxSpeed = 64
    });

    // Lower cascade to 200 while driving to (19.01, -17.07) and keep clawlift at -90 deg
    cascade.move_absolute(200, 100);
    clawlift.move_absolute(-90, 100);

    chassis.moveToPoint(19.01, -17.07, 2500, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 40
    });
    chassis.waitUntilDone();

    // Maintain backward drive contact (-75) against the goal
    left_motors.move(-75);
    right_motors.move(-75);

    // Lower cascade down to -10 right before releasing
    cascade.move_absolute(-10, 100);
    pros::delay(400);

    // Stop holding first, then open slowly at 50 RPM
    clawgrab.brake();
    pros::delay(50);
    clawgrab.move_relative(250, 50);
    pros::delay(850);
    clawgrab.brake();

    // Drive forward 3 inches further away from the goal to (7, -17.07) (50% speed)
    chassis.moveToPoint(7, -17.07, 2000, {
        .forwards = true,
        .maxSpeed = 64,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Turn right from 270 degrees to 322 degrees (aimed dead-straight at (22.01, -35.95))
    chassis.turnToHeading(322, 2000, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // Open claw to max (127), set clawlift to -200 deg, and lift cascade to absolute 90 (250 - 160)
    clawgrab.move(127);
    clawlift.move_absolute(-225, 100);
    cascade.move_absolute(90, 100);

    // First part of the reverse drive directly along the straight line to 2.5 inches short (20.45, -34.00)
    chassis.moveToPoint(20.35, -33.90, 2500, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 30
    });
    chassis.waitUntilDone();

    // Final 2.5 inches straight onto (22.01, -35.95) at 35 speed
    chassis.moveToPoint(21.02, -36.98, 3500, {
        .forwards = false,
        .maxSpeed = 35,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Close claw (-127) and hold (-50) once arrived
    clawgrab.move(-127);
    pros::delay(250);
    clawgrab.move(-50);

    // Lift cascade to absolute 440 (600 - 160) while turning left to 192 degrees (mirrored from 168 -> 192)
    cascade.move_absolute(440, 100);
    chassis.turnToHeading(192, 2500, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // Lift cascade to absolute 1640 (1800 - 160) and raise clawlift to 200 deg while driving backward to (24, -23.70)
    cascade.move_absolute(1640, 100);
    clawlift.move_absolute(200, 100);

    chassis.moveToPoint(24.50, -22.2, 3000, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // Drop cascade to absolute 1240 (1400 - 160) before releasing, then open claw
    cascade.move_absolute(1240, 100);
    pros::delay(400);

    clawgrab.brake();
    pros::delay(300);
    clawgrab.move(127);
    pros::delay(300);

    // Lower cascade to absolute 90 (250 - 160) and clawlift (-200 deg) to pickup position WHILE driving away
    cascade.move_absolute(90, 100);
    clawlift.move_absolute(-200, 100);

    // 1. Drive forward from (24, -23.70) to (22.01, -35.95) (50% speed, clawgrab stays open at 127)
    chassis.moveToPoint(22.01, -35.95, 3000, {
        .forwards = true,
        .maxSpeed = 64,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 2. Turn right from 192 degrees to 240 degrees (mirrored from 120 -> 240) (50% speed)
    chassis.turnToHeading(240, 2000, {
        .maxSpeed = 64
    });
    chassis.waitUntilDone();

    // 3. First part of reverse drive toward (40.38, -19.69) at 50% speed (clawgrab stays at 127)
    chassis.moveToPoint(36.4, -22.8, 3000, {
        .forwards = false,
        .maxSpeed = 64,
        .minSpeed = 25
    });
    chassis.waitUntilDone();

    // 4. Final ~5 inches slow (.maxSpeed = 25) onto (40.38, -19.69) while clawgrab stays at 127
    chassis.moveToPoint(40.38, -19.69, 3500, {
        .forwards = false,
        .maxSpeed = 25,
        .minSpeed = 0
    });
    chassis.waitUntilDone();

    // 5. Close claw (-127) and hold (-50) once arrived
    clawgrab.move(-127);
    pros::delay(250);
    clawgrab.move(-50);
}

