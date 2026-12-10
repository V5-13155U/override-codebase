#include "main.h"
#include "pros/rtos.hpp"

void autonomous() {
    // Robot starts at (0, 0), facing straight ahead (0 degrees)
    chassis.setPose(0, 0, 0);

    // Drive straight forward 5 inches
    chassis.moveToPoint(0, 5, 2000);

    // Wait until it's done
    chassis.waitUntilDone();
}