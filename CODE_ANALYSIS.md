# Code Analysis

What the robot code does today, and what looks like it won't work.

**Scope:** the robot has no intake, and `intake.cpp` and `intake.h` have been deleted. `src/devices.cpp` is treated as the correct description of the robot's hardware.

**How it was checked:** every `.cpp` file was run through the PROS compiler with the Makefile's flags. A full trial build and link was also done outside the project. Nothing was uploaded or run on a robot.

## Summary

1. **The project compiles and links, and the driver controls are in place.** The driver can now use the drivetrain, cascade, claw, toggle and roof toggle.
2. **`test()` still runs at the start of driver control.** After an autonomous period, it closes the claw as the driver takes over.
3. **The autons still don't use MCL's coordinates.** No routine starts from the robot's real position on the field.
4. **There are still two different sets of distance sensor positions.** `distanceReset.cpp` and `particle.cpp` disagree by almost 8 inches for the front sensor.
5. **Setting the position can collide with the tracking task,** which could cause an occasional crash.

### Fixed since the last analysis

- `distanceReset()` and its `Sensor` list are in the project, with the sensor names updated to match.
- `autoClamp()` and the other claw functions are in `claw.cpp` and `claw.h`, identical to the `7405B` versions.
- All five distance sensors are now defined in `devices.cpp`. `odom.cpp` uses those instead of creating its own.
- `front_left_distance` is no longer declared.
- `intake.cpp` and `intake.h` have been deleted.
- `autons.cpp` includes `claw.h` instead of `intake.h`.
- The remaining intake references and old device code in `main.cpp` have been removed or commented out.
- `distanceReset()` now puts (0, 0) at the field center and uses the same wall positions as MCL.
- The cascade's brake mode and zero position now apply to all three motors, except at `autons.cpp:81`.
- The driver loop works again, including its delay. It is the same as the one in `7405B`.
- `autoClamp()` now runs on every pass of the driver loop, and the claw and cascade buttons work correctly with the automatic lift.

## What the code does

This is a VEX V5 project using PROS 4.2.1 and a modified copy of LemLib. The modification replaces normal position tracking with **Monte Carlo Localization (MCL)**.

| File | Purpose |
|---|---|
| `src/main.cpp` | Startup, autonomous entry point, driver control |
| `src/devices.cpp`, `include/devices.h` | Motors, sensors, pistons, PID settings, chassis |
| `src/autons.cpp` | Autonomous routines |
| `src/claw.cpp`, `include/claw.h` | Claw control and automatic clamping |
| `src/distanceReset.cpp` | Corrects the position using distance to the field walls |
| `src/lemlib/chassis/odom.cpp` | Position tracking and the MCL loop |
| `src/particle.cpp` | One MCL position guess: how it moves and how it is scored |
| `src/screen.cpp` | Touchscreen auton selector (currently turned off) |
| `src/mclDistSensor.cpp`, `src/utils.cpp` | Small helpers that nothing uses |
| `src/lemlib/` (the rest) | LemLib: PID, motions, drive curves, logging |

### Startup: `initialize()`

Resets the vertical tracking wheel, starts the LCD, calibrates the IMU, starts position tracking, then updates the LCD every 100 ms with the MCL position, heading, wheel-only ("OLD") position, calculation time in microseconds, and front sensor confidence.

### Autonomous: `autonomous()`

Only runs `test()`, which sets the position to (0, 0, 0), toggles the claw and calls `autoClamp()` once. The auton selector is commented out.

| Routine | Starting position | Status |
|---|---|---|
| `test()` | (0, 0, 0) | Called by `autonomous()` **and** `opcontrol()` |
| `skills()` | (0, 0, 0) | Not called |
| `loaderSide()`, `farSide()` | (0, 0, 0) | Not called, and not declared in `autons.h` |
| `loader3pin()`, `skills2()` | (73, 0, 0), then `distanceReset()` | Not called, and not declared in `autons.h` |

The routines drive to a point, move the cascade to a preset position, and toggle the claw to grab or release a pin.

### Driver control: `opcontrol()`

Runs `test()`, sets the drivetrain and cascade to coast when stopped, then loops every 15 ms:

| Control | Action |
|---|---|
| Left stick Y, right stick X | Drive and turn |
| L2 / L1 (hold) | Run the cascade in the positive / negative direction (negative is up, according to `claw.h`) |
| R1 | Open or close the claw |
| R2 (hold) | Run the toggle motor |
| A | Turn automatic clamping on or off (short rumble = on, long = off) |
| B | Open or close the roof toggle |

`autoClamp()` runs on every pass. After an automatic clamp, the cascade stays under automatic control until the driver presses L1 or L2.

### Automatic clamping: `autoClamp()`

Each call closes the claw if all of these are true:

- automatic clamping is on (it starts on);
- the claw is open;
- at least 1 second has passed since the claw functions last moved the claw;
- the cascade is within 300 encoder units of the bottom;
- the claw sensor sees something close enough: 55 mm when stopped, rising to 270 mm at full speed.

It then raises the cascade by 100 units. It checks once and returns immediately, and it never opens the claw.

### Position correction: `distanceReset(close, far, right, left)`

You choose which sensor faces each wall, or `NONE`. It reads each one, works out the robot's x and/or y, and calls `chassis.setPose()`. Coordinates are measured from the field center, with the walls at -70.75 and 70.75, the same as MCL. The robot must be still. A sensor with no valid reading is skipped after 500 ms, with no warning.

`distanceReset(BACK, NONE, NONE, NONE)`, as used in the autons, corrects **y only**. x stays as it was.

### How MCL works here

MCL keeps 500 guesses ("particles") of where the robot is. About every 10 ms it:

1. Measures movement from the tracking wheels, and heading from the IMU.
2. Moves every particle by that amount plus some random noise.
3. Reads the front, left and right distance sensors.
4. Works out what each particle *should* see, given the field walls, and scores it against the real readings. Readings outside 1–70 inches are ignored.
5. When too few particles have good scores, resamples in favor of the better ones.
6. Reports the weighted average as the robot's position.

Heading comes only from the IMU. The back sensor is used by `distanceReset()` but not by MCL.

## Problems to fix

### High priority

Fix these before a match, or before relying on the autons.

**1. `test()` runs at the start of driver control** (`main.cpp:118`). It resets the position to (0, 0, 0) and toggles the claw. The claw starts closed, so `test()` in autonomous opens it, and `test()` again in driver control closes it. Delete this line.

**2. The autons don't use MCL's coordinates.** MCL and `distanceReset()` both put (0, 0) at the field center, with walls at ±70.75 inches.

| Routine | Starts at | Problem |
|---|---|---|
| `loader3pin()`, `skills2()` (`autons.cpp:9, 79`) | (73, 0) | Outside the walls |
| `skills()`, `loaderSide()`, `farSide()`, `test()` | (0, 0) | Tells MCL the robot is at the field center |

- **Starting at x = 73:** MCL moves any particle outside the walls to a *random* place (`particle.cpp:77-81`), so the reported position would jump to roughly the field center almost at once. `distanceReset(BACK, NONE, NONE, NONE)` can't fix this, because it only corrects y.
- **Starting at (0, 0):** the sensor readings won't match the field center, so MCL pulls the position away from the auton's coordinates.

Each routine needs its real starting position, measured from the field center, and its target points converted to match:

| Routine | New x | New y |
|---|---|---|
| `loader3pin()`, `skills2()` | old x - 73 + real starting x | old y - 70.75 |
| Those starting at (0, 0) | old x + real starting x | old y + real starting y |

The second row only works if the robot starts out facing the far wall. If it faces another way, the points and headings must be rotated too. `toggleMCL()` is not a workaround, because the outside-the-walls check still runs while MCL is paused.

**3. The two sets of sensor positions disagree.** Inches from the tracking center, written as (right, forward):

| Sensor | MCL (`particle.cpp:26-33`) | `distanceReset.cpp:46-47` | Biggest difference |
|---|---|---|---|
| Front | (-4.27, 0) | (0.25, 7.88) | 7.9 in |
| Right | (4.53, 0) | (4.55, 3.5) | 3.5 in |
| Left | (-4.53, 0) | (-4.75, -0.5) | 0.5 in |

With the front value, MCL would misjudge the distance to the wall ahead by almost 8 inches. A comment in `distanceReset.cpp` says only the front "forward" and right "right" values were measured. Measure the rest, including the back sensor, and use the same numbers in both files.

**4. Setting the position can collide with tracking.** `chassis.setPose()` clears and rebuilds the particle list while the tracking task may be using it, and there is no lock (the mutexes are commented out at `odom.cpp:35-36`). This could cause an occasional crash or bad position that is hard to reproduce. Every auton calls `setPose()`, and `distanceReset()` calls it again.

### Medium priority

These can cause wrong behavior in some situations.

**5. `clawInit()` is never called.** It sets the cascade's zero position on all three motors. `autoClamp()` uses that zero to decide whether the cascade is at the bottom, and it now runs throughout driver control. If the zero is wrong, automatic clamping may not work, or may work at the wrong height. Call `clawInit()` in `initialize()`, with the lift fully down.

**6. The autons don't really use `autoClamp()`.** Only `test()` calls it, once, straight after telling the claw to open. It would only clamp something already within 55 mm. To use it in an auton, call it repeatedly while driving toward the pin.

**7. One cascade setting still reaches only one motor.** `autons.cpp:81`, in `skills2()`, uses `set_brake_mode()`, which affects only the first motor (port 5). Use `set_brake_mode_all()`, as the other routines do.

**8. The cascade and toggle share port 10.** The configuration is taken as correct, and the driver code allows for it, but `skills()` does not. There, `toggle.move(-127)` spins port 10 for 375 ms *after* the cascade is zeroed (`autons.cpp:202-207`), so that motor starts its next move from a different position than ports 5 and 6. Zero the cascade after moving the toggle instead.

**9. A failed IMU calibration would break the heading.** The fallback compares the vertical tracking wheel (offset 5.5) with the right drive motors (offset 5.45) and divides by the difference, 0.05 (`odom.cpp:174-175`). Tiny differences would become huge heading changes.

### Low priority

These have a small effect, or none today.

- **The joystick curves are no longer used.** The driver loop sends the raw joystick values to the motors, so `throttle_curve` and `steer_curve` do nothing. To use them, call `chassis.arcade(dir, turn)` instead of the two `move()` lines (`main.cpp:140-141`).
- **The cascade is set to coast in driver control** (`main.cpp:132`). If the lift sinks when the buttons are released, use `pros::E_MOTOR_BRAKE_HOLD`.
- **Two unused motor groups:** `left_mg` and `right_mg` (`main.cpp:133-134`) list ports used by a distance sensor (16) and a tracking wheel (19), and by motors that already belong to other groups (7 and 10). They do nothing as written, but should be deleted so nobody uses them by mistake.
- **Negative speed:** `cascade.move_absolute(100, -127)` and similar (`autons.cpp:221, 245, 337, 361`). The second value is a maximum speed in RPM, and the target position sets the direction. Use a positive number.
- **Speed limit not kept:** within 7.5 inches of a target, `moveToPoint` raises the limit to at least 60, so `.maxSpeed = 10` at `autons.cpp:105` won't hold.
- **Some position resets don't last:** `chassis.setPose(Pose)` and `resetLocalPosition()` don't move the particles, so x and y return to the old values on the next update. Use `setPose(x, y, theta)`. Nothing calls the other two today.
- **"OLD" position on the LCD:** starts at (-48, -48) and ignores `setPose()`, so it can't be compared directly with the MCL position.
- **MCL ignores field objects:** it only knows about walls. A goal, pin or robot in front of a sensor looks like a wrong wall distance.
- **Speed estimates:** they assume exactly 10 ms per update, but the real time is 10 ms plus the calculation time.
- **`distance_offset()` would print nonsense** (`distanceReset.cpp:25-30`). It prints whole numbers using `%.2f`; use `%d`. Nothing calls it today.

## Leftovers to clean up

None of these cause an error today.

- **Declared but not defined; using one would cause a linker error:** `left_distance_offset` and `front_left_distance_offset` in `devices.h`; `right()`, `right9ball()`, `left()`, `fiveInch()` and `distanceResetLeft()` in `autons.h`.
- **Don't uncomment `devices.cpp:9`.** `left_distance` is now defined at line 19, so it would be defined twice.
- **Old robot code in `autons.cpp`:** the commented-out `skills()` at the bottom of the file still uses the old intake motors and pistons. It has no effect and can be deleted.
- **Old robot code in `main.cpp`:** the commented-out block at lines 219-299, and the unused variables at lines 11-16. **Don't bring back the old device definitions:** motor ports 9 and 10 and piston ports G and H are now used by other devices.
- **Unused devices:** `cascadeDown` and `potentiometer`.
- **`distanceReset.cpp`:** `#pragma once` belongs only in header files (harmless compiler warning), and `on_center_button()` is unused.

## Suggested order of fixes

1. Delete the call to `test()` in `opcontrol()`, and call `clawInit()` in `initialize()`.
2. Protect the particle list with a mutex.
3. Measure the distance sensor positions and use the same numbers in both files.
4. Measure where the robot starts for each routine, then convert the starting positions and target points.
5. Use `set_brake_mode_all()` at `autons.cpp:81`, and zero the cascade after the toggle moves in `skills()`.
