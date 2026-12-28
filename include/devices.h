#pragma once

#include "main.h"
#include "pros/adi.hpp"
#include "pros/misc.hpp"

extern pros::MotorGroup left_motor_group;
extern pros::MotorGroup right_motor_group;
extern pros::MotorGroup cascade;
extern pros::MotorGroup cascadeDown;
extern pros::Motor toggle;

extern pros::Imu imu;
extern pros::Rotation horizontal_rotation;
extern pros::Rotation vertical_rotation;
extern lemlib::OdomSensors sensors;
//dist reset
enum Sensor { NONE = -1, FRONT, RIGHT, BACK, LEFT };
void distanceReset(Sensor close, Sensor far, Sensor right, Sensor left);

extern pros::Distance backward_distance;
extern pros::Distance left_distance;
extern pros::Distance right_distance;
extern pros::Distance front_distance;
extern pros::Distance clawdistance;




//extern pros::Distance left_distance;
//extern pros::Distance front_left_distance;
extern double left_distance_offset;
extern double front_left_distance_offset;

extern lemlib::Chassis chassis;

extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern lemlib::ExpoDriveCurve throttle_curve;
extern lemlib::ExpoDriveCurve steer_curve;

extern pros::Controller controller;

extern pros::adi::AnalogIn potentiometer;

extern pros::adi::Pneumatics claw;
extern pros::adi::Pneumatics roofToggle;