#pragma once

#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "devices.h"
#include "autons.h"
//#include "claw.h"

/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
// bool readyToClamp = true; // moved to claw.cpp
void on_center_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
}
void distance_offset(){
	pros::lcd::print(0, "forward: %.2f", front_distance.get());
	pros::lcd::print(1, "backward: %.2f", backward_distance.get());
	pros::lcd::print(2, "right: %.2f", right_distance.get());
	pros::lcd::print(3, "left: %.2f", left_distance.get());
}

constexpr double HALF_FIELD = 70.75;   // changed from 144.0 (the full length of the field) to 70.75 (half of the field) so the coordinates match with MCL

// Pick which sensor reads each wall. Origin = center of the field.
// x: -70.75 = left wall, 70.75 = right wall. y: -70.75 = close wall, 70.75 = far wall.
// Heading 0 = facing the far wall (LemLib standard).
// Reads each assigned sensor once (robot must be still), then sets X/Y.
// e.g. distanceReset(BACK, NONE, NONE, LEFT); // back sees close wall, left sees left wall
void distanceReset(Sensor close, Sensor far, Sensor right, Sensor left)
{
    pros::Distance* sens[4] = {&front_distance, &right_distance,
                               &backward_distance, &left_distance};
    // sensor position from the tracking center (in): fwd = toward robot front, rgt = toward robot right
    // FRONT fwd and RIGHT rgt are measured on this robot, the rest are still TODO
    //NEEDS TO MATCH WITH MCL
    const double fwd[4]   = {7.88, 3.5,  -5.03,  -0.5};
    const double rgt[4]   = {0.25, 4.55, -5.125, -4.75};
    const double mount[4] = {0, 90, 180, -90};   // direction each sensor faces vs. robot front

    // wall order: 0 = close, 1 = far, 2 = right, 3 = left
    Sensor assign[4] = {close, far, right, left};

    lemlib::Pose pose = chassis.getPose();
    double th = pose.theta * M_PI / 180.0;

    double xSum = 0, ySum = 0;
    int xN = 0, yN = 0;

    for (int w = 0; w < 4; w++)
    {
        if (assign[w] == NONE) continue;
        int i = assign[w];

        // keep reading until the sensor gives a valid value (it updates every ~33 ms
        // and can return 0 / an error right after startup). Gives up after 500 ms
        // so a sensor that's unplugged or sees no wall can't freeze the auton.
        double mm = sens[i]->get();
        int start = pros::millis();
        while ((mm <= 0 || mm >= 2000) && pros::millis() - start < 500)
        {
            pros::delay(10);
            mm = sens[i]->get();
        }
        if (mm <= 0 || mm >= 2000) continue;            // still nothing: unplugged or no wall in range
        double d = mm / 25.4;                           // mm -> in
        double a = th + mount[i] * M_PI / 180.0;        // beam direction in field frame
        double sa = sin(a), ca = cos(a);                // +x and +y components of the beam

        // The beam has to actually point at the wall you assigned (within ~25 deg of square)
        const double MIN_ALIGN = 0.9;

        if (w == 0 && ca < -MIN_ALIGN)                  // close wall, y = -70.75
        {
            ySum += (-HALF_FIELD - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 1 && ca > MIN_ALIGN)              // far wall, y = 70.75
        {
            ySum += (HALF_FIELD - d * ca) - fwd[i] * cos(th) + rgt[i] * sin(th);
            yN++;
        }
        else if (w == 2 && sa > MIN_ALIGN)              // right wall, x = 70.75
        {
            xSum += (HALF_FIELD - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
        else if (w == 3 && sa < -MIN_ALIGN)             // left wall, x = -70.75
        {
            xSum += (-HALF_FIELD - d * sa) - fwd[i] * sin(th) - rgt[i] * cos(th);
            xN++;
        }
    }

    if (xN || yN)
        chassis.setPose(xN ? xSum / xN : pose.x,
                        yN ? ySum / yN : pose.y,
                        pose.theta);
}

// Pick which sensor reads each wall. Origin = center of the field.
// x: -70.75 = left wall, 70.75 = right wall. y: -70.75 = close wall, 70.75 = far wall.
// Heading 0 = facing the far wall (LemLib standard).
