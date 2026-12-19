#include "main.h"
#include <cmath>

const int CLAW_LIFT_SPD   = 30;
const int CLAW_MACRO_HOLD = -50;

const double CASCADE_TARGET_DEG   = 960.0;
const double CLAWLIFT_TARGET_DEG  = 550.0;
const int    CASCADE_MACRO_SPD    = static_cast<int>(127 * 0.7);
const double TOLERANCE_DEG        = 15.0;
const uint32_t CASCADE_DELAY_MS   = 500;
const uint32_t MACRO_TIMEOUT_MS   = 3500;

void opcontrol() {
    pros::Controller controller(pros::E_CONTROLLER_MASTER);

    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    clawgrab.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    cascade.tare_position_all();

    bool macro_active = false;
    bool cascade_running = false;
    bool clawlift_running = false;
    double cascade_dir = 1.0;
    double clawlift_dir = 1.0;
    uint32_t macro_start_ms = 0;

    bool low_speed_mode = false;

    auto curve = [](int input) -> int {
        const int deadband = 5;
        const double expo = 0.45;

        if (std::abs(input) < deadband)
            return 0;

        double x = input / 127.0;
        x = expo * x * x * x + (1.0 - expo) * x;

        return static_cast<int>(x * 127.0);
    };

    controller.print(0, 0, "MACRO: IDLE");

    while (true) {
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            low_speed_mode = !low_speed_mode;
        }

        double drive_speed_multiplier = low_speed_mode ? 0.4 : 1.0;

        int leftPower = static_cast<int>(curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) * drive_speed_multiplier);
        int rightPower = static_cast<int>(curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) * drive_speed_multiplier);

        left_motors.move(leftPower);
        right_motors.move(rightPower);

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            if (macro_active) {
                macro_active = false;
                cascade_running = false;
                clawlift_running = false;
                cascade.brake();
                clawlift.brake();
                clawgrab.brake();
                controller.rumble("-");
                controller.print(0, 0, "MACRO: STOP");
            } else {
                cascade_dir = (cascade.get_position() < CASCADE_TARGET_DEG) ? 1.0 : -1.0;
                clawlift_dir = (clawlift.get_position() < CLAWLIFT_TARGET_DEG) ? 1.0 : -1.0;

                cascade_running = true;
                clawlift_running = true;
                macro_active = true;
                macro_start_ms = pros::millis();
                controller.rumble("..");
                controller.print(0, 0, "MACRO: RUN ");
            }
        }

        if (macro_active) {
            uint32_t elapsed = pros::millis() - macro_start_ms;
            bool timed_out = elapsed > MACRO_TIMEOUT_MS;

            if (cascade_running) {
                if (elapsed >= CASCADE_DELAY_MS) {
                    double c_pos = cascade.get_position();
                    bool c_reached = (cascade_dir > 0)
                        ? (c_pos >= CASCADE_TARGET_DEG - TOLERANCE_DEG)
                        : (c_pos <= CASCADE_TARGET_DEG + TOLERANCE_DEG);

                    if (c_reached || timed_out) {
                        cascade_running = false;
                        cascade.brake();
                    } else {
                        cascade.move(static_cast<int>(CASCADE_MACRO_SPD * cascade_dir));
                    }
                } else {
                    cascade.brake();
                }
            }

            if (clawlift_running) {
                double cl_pos = clawlift.get_position();
                bool cl_reached = (clawlift_dir > 0)
                    ? (cl_pos >= CLAWLIFT_TARGET_DEG - TOLERANCE_DEG)
                    : (cl_pos <= CLAWLIFT_TARGET_DEG + TOLERANCE_DEG);

                if (cl_reached || timed_out) {
                    clawlift_running = false;
                    clawlift.brake();
                } else {
                    clawlift.move(static_cast<int>(CLAW_LIFT_SPD * clawlift_dir));
                }
            }

            if (!cascade_running && !clawlift_running) {
                macro_active = false;
                clawgrab.brake();
                controller.rumble("---");
                controller.print(0, 0, "MACRO: DONE");
            }
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        if (!macro_active) {
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                cascade.move(127);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                cascade.move(-51);
            } else {
                cascade.brake();
            }

            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) {
                clawlift.move(CLAW_LIFT_SPD);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) {
                clawlift.move(-CLAW_LIFT_SPD);
            } else {
                clawlift.brake();
            }
        }

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            clawgrab.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A)) {
            clawgrab.move(-127);
        } else if (macro_active) {
            clawgrab.move(CLAW_MACRO_HOLD);
        } else {
            clawgrab.brake();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            intake_lifter.toggle();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            side_toggle.toggle();
        }

        pros::delay(10);
    }
}