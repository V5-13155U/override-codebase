#include "main.h"
#include <algorithm>
#include <cmath>

const int CLAW_LIFT_SPD   = 30;
const int CLAW_MACRO_HOLD = -50;

// --- AUTO SLOW DRIVETRAIN CONSTANTS ---
const double AUTO_SLOW_START = 500.0;   // Start slowing down above this cascade height
const double AUTO_SLOW_MAX   = 1007.0;  // Reach minimum speed at this height
const double MIN_DRIVE_MULT  = 0.5;     // Slowest allowed speed (50%)

// --- LEFT MACRO CONSTANTS ---
const double CASCADE_TARGET_DEG       = 800.0;
const double CLAWLIFT_TARGET_DEG      = 0.0;
const double CLAWLIFT_START_THRESHOLD = -300.0;
const int    CASCADE_MACRO_SPD        = static_cast<int>(127 * 0.7);
const double TOLERANCE_DEG            = 15.0;
const uint32_t MACRO_TIMEOUT_MS       = 3500;

// --- RIGHT MACRO (INTAKING) CONSTANTS ---
const uint32_t OPEN_CLAW_MS           = 300;     // Step 1: guarantee claw is open
const double   INTAKE_CASCADE_X       = 880.0;   // Step 2: cascade X (lowered from 1007.0)
const uint32_t PARTIAL_CLOSE_MS       = 60;      // Step 3: timer for ~75% open
const int      PARTIAL_CLOSE_SPD      = -35;     // Gentler speed for partial close
const double   INTAKE_CLAW_FOLD_DEG   = -1262.0; // Step 4: clawlift folded inward
const double   INTAKE_CASCADE_Y       = 400.0;   // Step 5: cascade down to Y
const uint32_t CLAMP_MS               = 300;     // Step 6: timer to clamp firmly
const double   INTAKE_CASCADE_LIFT    = 500.0;   // Step 7: cascade lift up (lowered from 605.0)

const int      INTAKE_CASCADE_DOWN_SPD = -51;    // Slower downward speed to avoid overshooting
const uint32_t INTAKE_STEP_TIMEOUT_MS  = 2500;   // Timeout per step

enum class IntakeStep {
    IDLE,
    OPEN_CLAW,
    GO_TO_X,
    PARTIAL_CLOSE,
    FOLD_CLAW,
    GO_TO_Y,
    CLAMP,
    LIFT_UP
};

void opcontrol() {
    pros::Controller controller(pros::E_CONTROLLER_MASTER);

    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    clawgrab.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // Cascade always starts at 0
    cascade.tare_position_all();

    // Auto-home clawlift: drive all the way forward (opposite of folding inward)
    controller.print(0, 0, "CLAW: HOMING");
    clawlift.move(CLAW_LIFT_SPD);
    pros::delay(800); // give it time to reach the hard stop
    pros::delay(100); // wait 0.1 sec against the stop
    clawlift.tare_position();
    clawlift.brake();

    // LEFT macro state
    bool macro_active = false;
    bool cascade_running = false;
    bool clawlift_running = false;
    double cascade_target = 0.0;
    double cascade_dir = 1.0;
    double clawlift_dir = 1.0;
    uint32_t macro_start_ms = 0;

    // RIGHT macro state
    IntakeStep intake_step = IntakeStep::IDLE;
    uint32_t intake_step_start_ms = 0;
    double intake_cascade_dir = 1.0;
    double intake_claw_dir = -1.0;

    uint32_t last_print = 0;

    auto curve = [](int input) -> int {
        const int deadband = 5;
        const double expo = 0.45;

        if (std::abs(input) < deadband)
            return 0;

        double x = input / 127.0;
        x = expo * x * x * x + (1.0 - expo) * x;

        return static_cast<int>(x * 127.0);
    };

    controller.print(0, 0, "MACRO: IDLE ");

    while (true) {
        if (pros::millis() - last_print > 100) {
            controller.print(1, 0, "CL:%4.0f C:%4.0f", clawlift.get_position(), cascade.get_position());
            last_print = pros::millis();
        }

        // --- EXPONENTIAL AUTO-SLOW DRIVETRAIN BASED ON CASCADE HEIGHT ---
        double c_height = cascade.get_position();
        double drive_mult = 1.0;
        if (c_height > AUTO_SLOW_START) {
            double t = (c_height - AUTO_SLOW_START) / (AUTO_SLOW_MAX - AUTO_SLOW_START);
            t = std::clamp(t, 0.0, 1.0);
            drive_mult = MIN_DRIVE_MULT + (1.0 - MIN_DRIVE_MULT) * std::pow(1.0 - t, 2.0);
        }

        int leftPower = static_cast<int>(curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y)) * drive_mult);
        int rightPower = static_cast<int>(curve(controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)) * drive_mult);

        left_motors.move(leftPower);
        right_motors.move(rightPower);

        // --- LEFT BUTTON: LIFT/SCORE MACRO ---
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            if (intake_step != IntakeStep::IDLE) {
                intake_step = IntakeStep::IDLE;
                cascade.brake();
                clawlift.brake();
                clawgrab.brake();
            }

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
                bool claw_tucked_back = clawlift.get_position() < CLAWLIFT_START_THRESHOLD;

                if (claw_tucked_back) {
                    cascade_target = cascade.get_position() + CASCADE_TARGET_DEG;
                    cascade_dir = 1.0;
                    clawlift_dir = (clawlift.get_position() < CLAWLIFT_TARGET_DEG) ? 1.0 : -1.0;

                    cascade_running = true;
                    clawlift_running = true;
                    macro_active = true;
                    macro_start_ms = pros::millis();
                    controller.rumble("..");
                    controller.print(0, 0, "MACRO: RUN ");
                } else {
                    controller.rumble(".");
                    controller.print(0, 0, "MACRO: CLAW!");
                }
            }
        }

        // --- RIGHT BUTTON: INTAKING MACRO ---
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            if (macro_active) {
                macro_active = false;
                cascade_running = false;
                clawlift_running = false;
                cascade.brake();
                clawlift.brake();
                clawgrab.brake();
            }

            if (intake_step != IntakeStep::IDLE) {
                intake_step = IntakeStep::IDLE;
                cascade.brake();
                clawlift.brake();
                clawgrab.brake();
                controller.rumble("-");
                controller.print(0, 0, "INTK: STOP ");
            } else {
                intake_step = IntakeStep::OPEN_CLAW;
                intake_step_start_ms = pros::millis();
                controller.rumble("..");
                controller.print(0, 0, "INTK: OPEN ");
            }
        }

        // --- EXECUTE LEFT MACRO ---
        if (macro_active) {
            uint32_t elapsed = pros::millis() - macro_start_ms;
            bool timed_out = elapsed > MACRO_TIMEOUT_MS;

            if (cascade_running) {
                double c_pos = cascade.get_position();
                bool c_reached = c_pos >= cascade_target - TOLERANCE_DEG;

                if (c_reached || timed_out) {
                    cascade_running = false;
                    cascade.brake();
                } else {
                    cascade.move(static_cast<int>(CASCADE_MACRO_SPD * cascade_dir));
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

        // --- EXECUTE RIGHT MACRO ---
        if (intake_step != IntakeStep::IDLE) {
            uint32_t step_elapsed = pros::millis() - intake_step_start_ms;
            bool step_timed_out = step_elapsed > INTAKE_STEP_TIMEOUT_MS;

            if (intake_step == IntakeStep::OPEN_CLAW) {
                if (step_elapsed >= OPEN_CLAW_MS) {
                    clawgrab.brake();
                    intake_cascade_dir = (cascade.get_position() < INTAKE_CASCADE_X) ? 1.0 : -1.0;
                    intake_step = IntakeStep::GO_TO_X;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: TO X ");
                } else if (step_timed_out) {
                    intake_step = IntakeStep::IDLE;
                    clawgrab.brake();
                    controller.rumble(".");
                    controller.print(0, 0, "INTK: O TO ");
                } else {
                    clawgrab.move(127);
                }
            } else if (intake_step == IntakeStep::GO_TO_X) {
                double c_pos = cascade.get_position();
                bool reached_x = (intake_cascade_dir > 0)
                    ? (c_pos >= INTAKE_CASCADE_X - TOLERANCE_DEG)
                    : (c_pos <= INTAKE_CASCADE_X + TOLERANCE_DEG);

                if (reached_x) {
                    cascade.brake();
                    intake_step = IntakeStep::PARTIAL_CLOSE;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: 75%  ");
                } else if (step_timed_out) {
                    intake_step = IntakeStep::IDLE;
                    cascade.brake();
                    controller.rumble(".");
                    controller.print(0, 0, "INTK: X TO ");
                } else {
                    int spd = (intake_cascade_dir > 0) ? CASCADE_MACRO_SPD : INTAKE_CASCADE_DOWN_SPD;
                    cascade.move(spd);
                }
            } else if (intake_step == IntakeStep::PARTIAL_CLOSE) {
                if (step_elapsed >= PARTIAL_CLOSE_MS) {
                    clawgrab.brake();
                    intake_claw_dir = (clawlift.get_position() < INTAKE_CLAW_FOLD_DEG) ? 1.0 : -1.0;
                    intake_step = IntakeStep::FOLD_CLAW;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: FOLD ");
                } else {
                    clawgrab.move(PARTIAL_CLOSE_SPD);
                }
            } else if (intake_step == IntakeStep::FOLD_CLAW) {
                double cl_pos = clawlift.get_position();
                bool reached_fold = (intake_claw_dir > 0)
                    ? (cl_pos >= INTAKE_CLAW_FOLD_DEG - TOLERANCE_DEG)
                    : (cl_pos <= INTAKE_CLAW_FOLD_DEG + TOLERANCE_DEG);

                if (reached_fold) {
                    clawlift.brake();
                    intake_cascade_dir = (cascade.get_position() < INTAKE_CASCADE_Y) ? 1.0 : -1.0;
                    intake_step = IntakeStep::GO_TO_Y;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: TO Y ");
                } else if (step_timed_out) {
                    intake_step = IntakeStep::IDLE;
                    clawlift.brake();
                    controller.rumble(".");
                    controller.print(0, 0, "INTK: F TO ");
                } else {
                    clawlift.move(static_cast<int>(CLAW_LIFT_SPD * intake_claw_dir));
                }
            } else if (intake_step == IntakeStep::GO_TO_Y) {
                double c_pos = cascade.get_position();
                bool reached_y = (intake_cascade_dir > 0)
                    ? (c_pos >= INTAKE_CASCADE_Y - TOLERANCE_DEG)
                    : (c_pos <= INTAKE_CASCADE_Y + TOLERANCE_DEG);

                if (reached_y) {
                    cascade.brake();
                    intake_step = IntakeStep::CLAMP;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: CLAMP");
                } else if (step_timed_out) {
                    intake_step = IntakeStep::IDLE;
                    cascade.brake();
                    controller.rumble(".");
                    controller.print(0, 0, "INTK: Y TO ");
                } else {
                    int spd = (intake_cascade_dir > 0) ? CASCADE_MACRO_SPD : INTAKE_CASCADE_DOWN_SPD;
                    cascade.move(spd);
                }
            } else if (intake_step == IntakeStep::CLAMP) {
                if (step_elapsed >= CLAMP_MS) {
                    intake_cascade_dir = (cascade.get_position() < INTAKE_CASCADE_LIFT) ? 1.0 : -1.0;
                    intake_step = IntakeStep::LIFT_UP;
                    intake_step_start_ms = pros::millis();
                    controller.print(0, 0, "INTK: LIFT ");
                } else {
                    clawgrab.move(-127);
                }
            } else if (intake_step == IntakeStep::LIFT_UP) {
                double c_pos = cascade.get_position();
                bool reached_lift = (intake_cascade_dir > 0)
                    ? (c_pos >= INTAKE_CASCADE_LIFT - TOLERANCE_DEG)
                    : (c_pos <= INTAKE_CASCADE_LIFT + TOLERANCE_DEG);

                if (reached_lift) {
                    cascade.brake();
                    intake_step = IntakeStep::IDLE;
                    controller.rumble("---");
                    controller.print(0, 0, "INTK: DONE ");
                } else if (step_timed_out) {
                    intake_step = IntakeStep::IDLE;
                    cascade.brake();
                    controller.rumble(".");
                    controller.print(0, 0, "INTK: L TO ");
                } else {
                    int spd = (intake_cascade_dir > 0) ? CASCADE_MACRO_SPD : INTAKE_CASCADE_DOWN_SPD;
                    cascade.move(spd);
                }
            }
        }

        // --- SWAPPED INTAKE: R2 = 127, R1 = -127 ---
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(-127);
        } else {
            intake.move(0);
        }

        bool any_macro_active = macro_active || (intake_step != IntakeStep::IDLE);

        if (!any_macro_active) {
            // --- CASCADE: L1 = 127 (up), L2 = -51 (down) ---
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
        } else if (macro_active || intake_step == IntakeStep::LIFT_UP) {
            clawgrab.move(CLAW_MACRO_HOLD);
        } else if (intake_step != IntakeStep::OPEN_CLAW && intake_step != IntakeStep::PARTIAL_CLOSE && intake_step != IntakeStep::CLAMP) {
            clawgrab.brake();
        }

        // --- SWAPPED PNEUMATICS: B = intake_lifter, X = side_toggle ---
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            intake_lifter.toggle();
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            side_toggle.toggle();
        }

        pros::delay(10);
    }
}
