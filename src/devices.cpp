#include "main.h"
#include "lemlib/chassis/chassis.hpp"

lemlib::MCLSettings settings(500);

pros::MotorGroup left_motor_group({-7, -8, -9}, pros::MotorGears::blue);
pros::MotorGroup right_motor_group({4, 3, 2}, pros::MotorGears::blue);

// pros::Distance left_distance(0);
// double left_distance_offset = 0.0; 
// pros::Distance front_left_distance(0);
// double front_left_distance_offset = 0.0;

pros::MotorGroup cascadeDown{-6, 5};
pros::MotorGroup cascade{ 5, -6, 10}; // port 10 is also the toggle motor below. flip to -10 if it fights 5/6
pros::Motor toggle{-10};

pros::Distance backward_distance(14);
pros::Distance left_distance(17);
pros::Distance right_distance(16);
pros::Distance front_distance(15);
pros::Distance clawdistance(12);


// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group, // left motor group
                              &right_motor_group, // right motor group
                              10.9, // track width
                              lemlib::Omniwheel::NEW_325,
                              450, // drivetrain rpm
                              1 // horizontal drift
);

// imu
pros::Imu imu(11);
pros::Rotation vertical_rotation(19);
pros::Rotation horizontal_rotation(18); 

// vertical tracking wheel
lemlib::TrackingWheel vertical_tracking_wheel(&vertical_rotation, lemlib::Omniwheel::NEW_2, 5.5);
lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_rotation, lemlib::Omniwheel::NEW_2, 3.5);


// odometry settings
lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1 &vertical_tracking_wheel
                            nullptr, // vertical tracking wheel 2
                            &horizontal_tracking_wheel, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2
                            &imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings lateral_controller(4.5, // proportional gain (kP)  //was 4
                                              0, // integral gain (kI)
                                              0, // derivative gain (kD)    //was 10
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              2, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(2, // proportional gain (kP) 1.72
                                              0, // integral gain (kI)
                                              9, // derivative gain (kD) // was 16
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              1, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

lemlib::ExpoDriveCurve throttle_curve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
); // 1.03

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
); // 1.03

// create the chassis
lemlib::Chassis chassis(drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors, // odometry sensors
                        settings,
                        &throttle_curve, 
                        &steer_curve
);

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::adi::AnalogIn potentiometer ('A'); // Auton selector

pros::adi::Pneumatics claw = pros::adi::Pneumatics('H', true);
pros::adi::Pneumatics roofToggle = pros::adi::Pneumatics('G', false);
