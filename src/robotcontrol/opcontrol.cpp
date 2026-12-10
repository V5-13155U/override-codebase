#include "main.h"
#include <cmath>

// ==========================================
// CLAW SETTINGS (TUNE THESE)
// ==========================================
const double CLAW_OPEN_POS   = 0;    // clawgrab position when fully open (robot starts with claw open)
const int    CLAW_SQUEEZE    = 50;   // power used to keep the claw closed on a pin (0-127)
const double CLAW_LIFT_SCORE = 800;  // clawlift height preset for Y
const double CLAW_LIFT_HIGH  = 950;  // clawlift height preset for Left Arrow

void opcontrol() {
    pros::Controller controller(pros::E_CONTROLLER_MASTER);

    // Keep track of where the lifts should hold their positions against gravity
    double claw_hold_position = clawlift.get_position();
    double cascade_hold_position = cascade.get_position();

    // Claw state: false = open, true = closed
    bool claw_closed = false;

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

        // Toggle drivetrain speed between 40% and 100% with each press of the Right Arrow
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            low_speed_mode = !low_speed_mode; // Flips between true and false
        }

        // Apply multiplier based on the current toggle state
        double drive_speed_multiplier = low_speed_mode ? 0.4 : 1.0;

        // Drivetrain control with exponential curves and speed scaling applied
        int leftPower = curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) * drive_speed_multiplier;
        int rightPower = curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) * drive_speed_multiplier;

        left_motors.move(leftPower);
        right_motors.move(rightPower);

        // Intake control (R1 = forward, R2 = reverse)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        // Y Button: Move claw up to scoring height
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            clawlift.move_absolute(CLAW_LIFT_SCORE, 100);
            claw_hold_position = CLAW_LIFT_SCORE;
        }

        // Left Arrow: Move claw to high position and set drivetrain to 40%
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            clawlift.move_absolute(CLAW_LIFT_HIGH, 100);
            claw_hold_position = CLAW_LIFT_HIGH;
            low_speed_mode = true;      // Set drivetrain speed to 40%
        }

        // Cascade control: Default is 100% speed going up (L1) and 40% speed going down (L2)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            cascade.move(127); // 100% speed going up
            cascade_hold_position = cascade.get_position();
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            cascade.move(-127 * 0.4); // 40% speed going down by default
            cascade_hold_position = cascade.get_position();
        } else {
            cascade.move_absolute(cascade_hold_position, 100);
        }

        // Claw lift control with active position holding (Up/Down arrows)
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
            clawlift.move(127);
            claw_hold_position = clawlift.get_position();
        } 
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            clawlift.move(-127);
            claw_hold_position = clawlift.get_position();
        } 
        else {
            clawlift.move_absolute(claw_hold_position, 100);
        }

        // Claw grab controls (X = close, B = open, A = open + reset drivetrain speed to 100%)
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            claw_closed = true;     // Close on the pin
        } 
        else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            claw_closed = false;    // Open
        } 
        else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            claw_closed = false;    // Open
            low_speed_mode = false; // Reset drivetrain speed to 100%
        }

        // Apply claw: closed = squeeze with light power so it keeps gripping, open = go to open position
        if (claw_closed) {
            clawgrab.move(CLAW_SQUEEZE);
        } 
        else {
            clawgrab.move_absolute(CLAW_OPEN_POS, 100);
        }

        pros::delay(10);
    }
}