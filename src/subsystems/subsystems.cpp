#include "main.h"
#include "lemlib/api.hpp"

// drivetrain configuration
pros::MotorGroup left_motors({-10, -7}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({4, 5}, pros::MotorGearset::blue);

// drivetrain settings
lemlib::Drivetrain drivetrain(
    &left_motors,
    &right_motors,
    11,                          // track width (in)
    lemlib::Omniwheel::NEW_325,  // wheel size
    360,                         // drivetrain rpm
    3                            // horizontal drift
);

// Lateral PID controller
lemlib::ControllerSettings lateral_controller(
    8,    // kP
    0,    // kI
    12.5,   // kD
    3,    // anti windup
    1,    // small error range (inches)
    100,  // small error range timeout (ms)
    3,    // large error range (inches)
    500,  // large error range timeout (ms)
    20    // maximum acceleration (slew)
);

// Angular PID controller
lemlib::ControllerSettings angular_controller(
    8,    // kP
    0.1,  // kI
    80,   // kD
    3,    // anti windup
    1,    // small error range (degrees)
    100,  // small error range timeout (ms)
    5,    // large error range (degrees)
    300,  // large error range timeout (ms)
    10    // maximum acceleration (slew)
);

// imu setup
pros::Imu imu(6);

// tracking wheel encoder setup
pros::Rotation vertical_encoder(11);    // make it -16 if odom reads backward
pros::Rotation horizontal_encoder(3);  // make it -13 if sideways reads the wrong way

lemlib::TrackingWheel vertical_tracking_wheel(
    &vertical_encoder,
    2.125,  // wheel diameter (in)
    0.55    // offset from tracking centre (in) - re-measure
);

lemlib::TrackingWheel horizontal_tracking_wheel(
    &horizontal_encoder,
    2.125,  // wheel diameter (in)
    0.55    // offset from tracking centre (in) - re-measure, front/back distance
);

// odometry settings
lemlib::OdomSensors sensors(
    &vertical_tracking_wheel,
    nullptr,
    &horizontal_tracking_wheel,
    nullptr,
    &imu
);

// chassis
lemlib::Chassis chassis(
    drivetrain,
    lateral_controller,
    angular_controller,
    sensors
);

// intake
pros::Motor intake(1, pros::MotorGearset::green);

// cascade lift
pros::MotorGroup cascade({2, -20}, pros::MotorGearset::red);

// claw
pros::Motor clawlift(9, pros::MotorGearset::green);
pros::Motor clawgrab(8, pros::MotorGearset::green); 

// pneumatics
pros::adi::Pneumatics intake_lifter('A', false);
pros::adi::Pneumatics side_toggle('B', false);
