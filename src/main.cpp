#include "main.h"
#include "devices.h"
#include "lemlib/chassis/odom.hpp"
#include "liblvgl/lv_conf_internal.h"
#include "liblvgl/misc/lv_area.h"
#include "screen.h"
#include "autons.h"
#include "claw.h"


int turn_divider = 1;
int right_voltage = 0;
int left_voltage = 0;
int bottom_intake_voltage = 0;
int top_intake_voltage = 0;
bool just_lowered_hood = false;
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
	vertical_rotation.reset();
	pros::lcd::initialize();
    chassis.calibrate();
	cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	clawInit();
	controller.clear();
	controller.set_text(0, 0, "Blub Blub");
	// sc.initialize();

    static pros::Task screen_task([&]() {
        while (true) {
			lemlib::Pose poseMCL = chassis.getPose();
			lemlib::Pose poseOLD = lemlib::getOldPose();
			std::uint32_t calculationTime = lemlib::getCalculationTime();
			std::int32_t confidenceFront = lemlib::getConfidence();
			pros::lcd::print(0, "MCL X: %f Y: %f", poseMCL.x, poseMCL.y);
			pros::lcd::print(1, "Theta: %f", poseMCL.theta);
			pros::lcd::print(2, "OLD X: %f Y: %f", poseOLD.x, poseOLD.y);
			pros::lcd::print(3, "Calculation Time: %d", calculationTime);
			pros::lcd::print(4, "Front Sensor Confidence: %d", confidenceFront);
            // sc.showInfoLabel(position.c_str());
            pros::delay(100); 
        }
    });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
    printf("starti9gn auto\n");
	// sc.state = RobotState::AUTONOMOUS;
	// switch(sc.selectedAuton) {
    //     case 0: left(); break;
    //     case 1: right(); break;
    //     case 2: skills(); break;
    //     case 3: /* do nothing */ break;
    //     default: break;
    // }
	// left();

	//skills();
	test();
	// right9ball();
	// fiveInch();
	// left();
}


/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */

// TEMPORARY TEST (1 of 2) - delete with src/odomLockTest.cpp
void runOdomLockTest();

void opcontrol() {
	// TEMPORARY TEST (2 of 2) - hold X + UP while driver control starts. Restart the program afterwards to drive.
	if (controller.get_digital(DIGITAL_X) && controller.get_digital(DIGITAL_UP)) {
		runOdomLockTest();
		return;
	}
	// END TEMPORARY TEST

	// sc.state = RobotState::DRIVER;
	//sc.hideSelector();

	// right9ball();	
	test();
	//skills();
	// chassis.setPose(-48, -48, 0);
	

	//right();
	
	


// bool done = true; // replaced by clawLiftActive()
	pros::Controller master(pros::E_CONTROLLER_MASTER);
	left_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	right_motor_group.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
	pros::MotorGroup left_mg({10, 16});    // Creates a motor group with forwards ports 1 & 3 and reversed port 2
	pros::MotorGroup right_mg({7, 19});  // Creates a motor group with forwards port 5 and reversed ports 4 & 6
	
	bool wasR2 = false; // so toggle only stops port 10 once on release, not every loop (port 10 is also in cascade)
	while (true) {
		int dir = master.get_analog(ANALOG_LEFT_Y);    // Gets amount forward/backward from left joystick
		int turn = master.get_analog(ANALOG_RIGHT_X);  // Gets the turn left/right from right joystick
		left_motor_group.move(dir + turn);
		right_motor_group.move(dir - turn);
		
		// pros::lcd::print(0, "%d %d %d", (pros::lcd::read_buttons() & LCD_BTN_LEFT) >> 2,
		//                  (pros::lcd::read_buttons() & LCD_BTN_CENTER) >> 1,
		//                  (pros::lcd::read_buttons() & LCD_BTN_RIGHT) >> 0);  // Prints status of the emulated screen LCDs

		// Arcade control scheme
		if (controller.get_digital(DIGITAL_L2)) {
			clawCancelLift(); // driver takes the cascade back from autoclamp
			cascade.move(127);
			//toggle.move(127);
			//lift.setTarget(0);
		}
		else if (controller.get_digital(DIGITAL_L1)) {
			clawCancelLift(); // driver takes the cascade back from autoclamp
			cascade.move(-127);
			//toggle.move(-127);
			//left_motor_group.move_voltage(50);
		}
		// else if(done) {
		else if (!clawLiftActive()) {
			cascade.move(0); 
		}
		if (controller.get_digital_new_press(DIGITAL_B)){
			roofToggle.toggle();
		}
		// if (controller.get_digital_new_press(DIGITAL_R1)) {
		// 	claw.toggle();		
		// 	
		// }
		// if(clawdistance.get()>500){
		// 	readyToClamp = true;
		// }
		// 
		// if ((clawdistance.get() < 60 + (240/127)/0.01*(exp(0.01*dir)-1))&&readyToClamp==true) {
		// 	claw.toggle();
		// 	
		// 	readyToClamp = false;
		// 	cascade.move_absolute(-600, 127);
		// 	done = false;
		// }

		// claw (see claw.h)
		if (controller.get_digital_new_press(DIGITAL_R1)) {
			clawToggle();
		}
		if (controller.get_digital_new_press(DIGITAL_A)) {
			autoClampToggle();
			controller.rumble(autoClampEnabled() ? "." : "-"); // short = on, long = off
		}
		// autoClamp(dir);
		autoClamp(); // scales on bot speed
	
		
		// if (controller.get_digital(DIGITAL_R2)){
		// 	toggle.move(-127);
		// }
		// else{
		// 	toggle.move(0);
		// }
		// R2 runs port 10 alone as the toggle (overrides cascade on port 10 while held)
		bool r2 = controller.get_digital(DIGITAL_R2);
		if (r2) {
			toggle.move(-127);
		}
		else if (wasR2) {
			toggle.move(0); // just released, hand port 10 back to cascade
		}
		wasR2 = r2;
		
		pros::delay(15);                               // Run for 20 ms then update
	

		// Potentiometer test 
		// int at = potentiometer.get_value();
		// pros::lcd::print(3, "Potentiometer Value: %d", at);

	
		/*
		All old pushback code
		
		// if (controller.get_digital_new_release(DIGITAL_R1) || controller.get_digital_new_release(DIGITAL_R2) || controller.get_digital_new_release(DIGITAL_L1) || controller.get_digital_new_release(DIGITAL_L2)) {
		if (controller.get_digital_new_release(DIGITAL_L1) || controller.get_digital_new_release(DIGITAL_L2) || controller.get_digital_new_release(DIGITAL_Y) || controller.get_digital_new_release(DIGITAL_R2)) {
			bottom_intake_voltage = 0;
			top_intake_voltage = 0;
			top_score.set_value(true);
			middlescore_piston.set_value(false);
		}
		
		// release descore
		if (controller.get_digital_new_release(DIGITAL_R1)) {
			descore.set_value(true);
		}

		// Intake (Both)
		if (controller.get_digital_new_press(DIGITAL_L2)) {
			top_score.set_value(false);
			bottom_intake_voltage = 127;
			top_intake_voltage = 127;
			printf("running intake\n");
		}

		// Intake (Bottom)
		if (controller.get_digital_new_press(DIGITAL_L1)) {
			bottom_intake_voltage = 127;
			printf("storing\n");
		}

		// Outtake
		if (controller.get_digital_new_press(DIGITAL_Y)) {
			bottom_intake_voltage = -127;
			top_intake_voltage = -127;
			printf("outtaking\n");
		}

		// Scraper (toggle)
		if (controller.get_digital_new_press(DIGITAL_RIGHT)) {
			scraper_piston.toggle();
			printf("scraper\n");
		}

		// Descore (toggle)
		if (controller.get_digital_new_press(DIGITAL_R1)) {
			descore.set_value(false);
		}

		if (controller.get_digital_new_press(DIGITAL_R2)) {
			middlescore_piston.set_value(true);
			bottom_intake_voltage = 127;
			top_intake_voltage = 127;
		}
		


        std::string currents = "Voltage Left: " + std::to_string(left_voltage) + "\n";
		currents += "Voltage Right: " + std::to_string(right_voltage) + "\n";

		

		// int dir = controller.get_analog(ANALOG_LEFT_Y);
		int turn = controller.get_analog(ANALOG_RIGHT_X) * 0.90;
		int volt = controller.get_analog(ANALOG_LEFT_Y);
		// turn = turn < 15 ? 0 : turn; // Deadzone for turning

		currents += "Turn: " + std::to_string(turn) + "\n";
		currents += "Volt: " + std::to_string(volt) + "\n";
		// sc.showInfoLabel(currents.c_str());

		// chassis.arcade(volt, turn, false, 0.75);
		chassis.arcade(volt, turn, false, 0.75);
		// left_motor_group.move(volt + turn);
		// right_motor_group.move(volt - turn);

		
		bottom_intake.move(bottom_intake_voltage);
		top_intake.move(top_intake_voltage);

		pros::delay(20);
		*/
	}
}