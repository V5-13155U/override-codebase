#include "main.h"
#include <cmath>

// ==========================================
// CLAW SETTINGS (TUNE THESE)
// ==========================================
const int CLAW_SQUEEZE  = 50;  // optional continuous grip power when closed (0-127)
const int CLAW_LIFT_SPD = 100; // manual speed for clawlift (0-127)

void opcontrol() {
    pros::Controller controller(pros::E_CONTROLLER_MASTER);

    // Enable V5 hardware brake hold on cascade, clawlift, and clawgrab
    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    clawgrab.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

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
        // 2. INTAKE CONTROL (R1 / R2)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        // ------------------------------------------
        // 3. CASCADE LIFT CONTROL (L1 / L2)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            cascade.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            cascade.move(-127 * 0.4);
        } else {
            cascade.brake(); // Engages E_MOTOR_BRAKE_HOLD
        }

        // ------------------------------------------
        // 4. CLAW LIFT CONTROL (Up / Down Arrows)
        // ------------------------------------------
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            clawlift.move(CLAW_LIFT_SPD);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            clawlift.move(-CLAW_LIFT_SPD);
        } else {
            clawlift.brake(); // Engages E_MOTOR_BRAKE_HOLD
        }

        // ------------------------------------------
        // 5. CLAW CLAMP CONTROL (Y = In, A = Out)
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
