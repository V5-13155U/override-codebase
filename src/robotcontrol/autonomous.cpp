    #include "main.h"

    void autonomous() {
        chassis.setPose(0, 0, 0);
        clawgrab.move(-50); // Actively squeezes/clamps shut
        cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        clawlift.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);    

        // Drive backward to (0, -5) at max speed (127)
        chassis.moveToPoint(0, -5, 2000, {.forwards = false, .maxSpeed = 127, .minSpeed = 127});
        chassis.waitUntilDone();
        cascade.move_relative(600, 100);

        // Simultaneous move: clawlift goes to 1 while cascade goes up another 600
        clawlift.move_absolute(1, 100);
        pros::delay(500);

        chassis.moveToPoint(0, -2, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 127});
        chassis.waitUntilDone();

        chassis.moveToPoint(0, -5, 2000, {.forwards = false, .maxSpeed = 127, .minSpeed = 127});
        chassis.waitUntilDone();

        chassis.moveToPoint(0, -2, 2000, {.forwards = true, .maxSpeed = 127, .minSpeed = 127});
        chassis.waitUntilDone();

        chassis.turnToHeading(270, 1000);
        chassis.waitUntilDone();

        chassis.moveToPoint(0, -5, 2000, {.forwards = false, .maxSpeed = 127, .minSpeed = 127});
        chassis.waitUntilDone(); 
        clawgrab.move_absolute(0, 100);   
        pros::delay(300);                 


        
    }
