#include "main.h"
#include <cmath>

// ==========================================
// CLAW & MACRO SETTINGS (TUNE THESE)
// ==========================================
const int CLAW_SQUEEZE  = 50;  // optional continuous grip power when closed (0-127)
const int CLAW_LIFT_SPD = 30;  // 30% of original 100 speed for clawlift (0-127)

// Macro settings (in motor degrees — tune signs/values to match your robot)
const double CASCADE_8_INCHES_DEG = 960.0; // motor degrees for 8 inches of cascade lift movement (measure & replace)
const double CLAWLIFT_TARGET_DEG  = 550.0; // desired clawlift target position (degrees — bumped slightly higher)
const int    CASCADE_MACRO_SPD    = static_cast<int>(127 * 0.7); // 70% cascade speed during macro (0-127)
const double TOLERANCE_DEG        = 15.0;  // how close counts as "at target"
const uint32_t MACRO_TIMEOUT_MS   = 3000;  // safety stop if a motor cannot reach target

void opcontrol() {
    pros::Controller controller(pros::E_CONTROLLER_MASTER);

    // Enable V5 hardware brake hold on cascade, clawlift, and clawgrab
    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    clawgrab.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // Macro state tracking
    bool macro_active = false;
    bool cascade_running = false;
    bool clawlift_running = false;
    double cascade_target = 0.0;
    double clawlift_dir = 1.0;
    uint32_t macro_start_ms = 0;

    // Drivetrain speed toggle state (false = 100% speed, true = 40% slow mode)
    bool low_speed_mode = false;

    // Joystick exponential curve function
    auto curve = [](int input) -> int {
        const int deadband = 5;
        const double expo = 0.45;

        if (std::abs(input) < deadband)
            return 0;

        double x = input / 127.0;
        x = expo * x * x * x + (1.0 - expo) * x;

        return static_cast<int>(x * 127.0);
    };

    while (true) {
        // ------------------------------------------
        // 1. DRIVETRAIN CONTROL
        // ------------------------------------------
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            low_speed_mode = !low_speed_mode;
        }

        double drive_speed_multiplier = low_speed_mode ? 0.4 : 1.0;

        int leftPower = curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) * drive_speed_multiplier;
        int rightPower = curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) * drive_speed_multiplier;

        left_motors.move(leftPower);
        right_motors.move(rightPower);

        // ------------------------------------------
        // 2. SIMULTANEOUS MOVE-UNTIL-TARGET MACRO (LEFT ARROW)
        //    (clawgrab is NOT touched at all)
        // ------------------------------------------
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            cascade_target = cascade.get_position() + CASCADE_8_INCHES_DEG;
            clawlift_dir = (clawlift.get_position() < CLAWLIFT_TARGET_DEG) ? 1.0 : -1.0;

            cascade_running = true;
            clawlift_running = true;
            macro_active = true;
            macro_start_ms = pros::millis();
        }

        if (macro_active) {
            bool timed_out = (pros::millis() - macro_start_ms) > MACRO_TIMEOUT_MS;

            if (cascade_running) {
                if (cascade.get_position() >= cascade_target - TOLERANCE_DEG || timed_out) {
                    cascade_running = false;
                    cascade.brake();
                } else {
                    cascade.move(CASCADE_MACRO_SPD);
                }
            }

            if (clawlift_running) {
                if (std::abs(clawlift.get_position() - CLAWLIFT_TARGET_DEG) <= TOLERANCE_DEG || timed_out) {
                    clawlift_running = false;
                    clawlift.brake();
                } else {
                    clawlift.move(static_cast<int>(CLAW_LIFT_SPD * clawlift_dir));
                }
            }

            if (!cascade_running && !clawlift_running) {
                macro_active = false;
            }
        }

        // ------------------------------------------
        // 3. INTAKE CONTROL (R1 / R2)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        // ------------------------------------------
        // 4. CASCADE LIFT CONTROL (L1 / L2)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            macro_active = false;
            cascade_running = false;
            cascade.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            macro_active = false;
            cascade_running = false;
            cascade.move(-127 * 0.4);
        } else if (!macro_active || !cascade_running) {
            cascade.brake(); // Engages E_MOTOR_BRAKE_HOLD
        }

        // ------------------------------------------
        // 5. CLAW LIFT CONTROL (Up / Down Arrows)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            macro_active = false;
            clawlift_running = false;
            clawlift.move(CLAW_LIFT_SPD);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            macro_active = false;
            clawlift_running = false;
            clawlift.move(-CLAW_LIFT_SPD);
        } else if (!macro_active || !clawlift_running) {
            clawlift.brake(); // Engages E_MOTOR_BRAKE_HOLD
        }

        // ------------------------------------------
        // 6. CLAW CLAMP CONTROL (Y = In, A = Out)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            clawgrab.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            clawgrab.move(-127);
        } else {
            clawgrab.brake(); // Engages E_MOTOR_BRAKE_HOLD wherever you release
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            intake_lifter.toggle();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            side_toggle.toggle();
        }

        // Essential PROS loop delay
        pros::delay(10);
    }
}