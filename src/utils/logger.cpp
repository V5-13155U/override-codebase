#include "main.h"

#define MVLIB_USE_SIMPLES
#include "mvlib/api.hpp"
#include "mvlib/Optional/lemlib.hpp"

void motionview_init() {
    auto& logger = mvlib::Logger::getInstance();
    logger.setBuildDate(__DATE__);

    mvlib::setOdom(&chassis);
    logger.setRobot({
        .leftDrivetrain = &left_motors,
        .rightDrivetrain = &right_motors,
    });

    logger.watch("Battery %", LogLevel::INFO, WatchMode::onInterval, 2_mvS,
        []() { return pros::battery::get_capacity(); });
    logger.watch("Cascade pos", LogLevel::INFO, WatchMode::onChange, 100_mvMs,
        []() { return static_cast<int>(cascade.get_position()); });
    logger.watch("Banshee lift pos", LogLevel::INFO, WatchMode::onChange, 100_mvMs,
        []() { return static_cast<int>(bansheelift.get_position()); });

    logger.start();
}

void mv_log(const char* msg) {
    mvlib::Logger::getInstance().info("%s", msg);
}