# Code Analysis

What the robot code does today, and what looks like it won't work.

**Scope:** `src/intake.cpp` is known to be unfinished, so its contents are not reviewed here. `src/devices.cpp` is treated as the correct description of the robot's hardware.

**How it was checked:** every `.cpp` file was run through the PROS compiler with the Makefile's flags. A trial build and partial link of everything except `main.cpp` and `intake.cpp` was also done outside the project. Nothing was uploaded or run on a robot.

## Summary

1. **The project still does not compile, but it is much closer.** Leaving `intake.cpp` aside, there are 9 errors: 1 in `autons.cpp` and 8 in `main.cpp`.
2. **`autons.cpp` needs one line:** `#include "claw.h"`. With it, the file compiles.
3. **`main.cpp` still uses six devices that no longer exist:** `bottom_intake`, `top_intake`, `scraper_piston`, `descore`, `middlescore_piston` and `top_score`.
4. **`distanceReset()` and MCL use different coordinates.** One puts (0, 0) at the corner of the field, the other at the center. This compiles, but the robot's position will be wrong.
5. **The project now has two different sets of distance sensor positions.** `distanceReset.cpp` and `particle.cpp` disagree by almost 8 inches for the front sensor.
6. **`autoClamp()` is not really in use yet.** It must run in a loop, but it is only called once, in `test()`.
7. **The driver has no control of the cascade, claw, toggle or roof toggle.**

### Fixed since the last analysis

- `distanceReset()` and its `Sensor` list are in the project, with the sensor names updated to match.
- `autoClamp()` and the other claw functions are in `claw.cpp` and `claw.h`, identical to the `7405B` versions.
- All five distance sensors are now defined in `devices.cpp`. `odom.cpp` uses those instead of creating its own.
- `front_left_distance` is no longer declared.

## What stops it compiling

### `autons.cpp`: 1 error

| Line | Problem | Fix |
|---|---|---|
| 195 | `autoClamp` was not declared | Add `#include "claw.h"` at the top |

### `main.cpp`: 8 errors, all from devices that don't exist

| Device | Lines in `main.cpp` |
|---|---|
| `bottom_intake` | 206 |
| `top_intake` | 207 |
| `scraper_piston` | 170 |
| `descore` | 125, 144, 176 |
| `middlescore_piston` | 139, 180 |
| `top_score` | 138, 149 |

These belonged to the previous robot. **Don't bring back their old definitions:** motor ports 9 and 10 and piston ports G and H are now used by other devices. The compiler reports only the first use of `descore`.

### Keeping `intake.cpp` out of the build

PROS builds every `.cpp` file in `src/`, so **nothing can be uploaded while an unfinished `intake.cpp` is there.** Until it is ready, either comment out its contents or rename it (for example `intake.cpp.txt`). Then also remove `intake.initialize()` at `main.cpp:30`, or the project will not link.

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

Resets the vertical tracking wheel, starts the LCD, calibrates the IMU, starts position tracking and the intake task, then updates the LCD every 100 ms with the MCL position, heading, wheel-only ("OLD") position, calculation time in microseconds, and front sensor confidence.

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

Runs `test()` first, then loops every 20 ms. Left stick Y drives and right stick X turns (scaled to 90%). Every button (L1, L2, R1, R2, Y and Right) controls a device from the old robot.

### Automatic clamping: `autoClamp()`

Each call closes the claw if all of these are true:

- automatic clamping is on (it starts on);
- the claw is open;
- at least 1 second has passed since the claw functions last moved the claw;
- the cascade is within 300 encoder units of the bottom;
- the claw sensor sees something close enough: 55 mm when stopped, rising to 270 mm at full speed.

It then raises the cascade by 100 units. It checks once and returns immediately, and it never opens the claw.

### Position correction: `distanceReset(close, far, right, left)`

You choose which sensor faces each wall, or `NONE`. It reads each one, works out the robot's x and/or y, and calls `chassis.setPose()`. The robot must be still. A sensor with no valid reading is skipped after 500 ms, with no warning.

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

## Problems that remain after it compiles

### High priority

**1. The autons, `distanceReset()` and MCL don't agree on where (0, 0) is.**

| Code | Where (0, 0) is | Field range |
|---|---|---|
| MCL (`particle.cpp:6-9`) | Field center | -70.75 to 70.75 |
| `distanceReset()`, `loader3pin()`, `skills2()` | Close-left corner | 0 to 144 |
| `skills()`, `loaderSide()`, `farSide()`, `test()` | The robot's starting spot | Depends on the start |

- **`loader3pin()` and `skills2()`** start at x = 73, which MCL considers outside the field. It moves outside particles to *random* places (`particle.cpp:77-80`), so the reported position would jump to roughly the field center almost at once. `distanceReset()` can't fix this: it leaves x alone here, and any corner-based position above 70.75 is also "outside".
- **The routines starting at (0, 0)** tell MCL the robot is at the field center. The sensor readings won't match, so the position gets pulled away from the auton's coordinates.
- **The field sizes differ too:** 144 inches in `distanceReset()` and 141.5 in MCL. Measure the real field and use one number.

If you choose field-center coordinates, `distanceReset()` should subtract half the field size from the x and y it calculates, and the auton points must be converted as well. `toggleMCL()` is not a workaround, because the outside-the-field check still runs while MCL is paused.

**2. The two sets of sensor positions disagree.** Inches from the tracking center, written as (right, forward):

| Sensor | MCL (`particle.cpp:25-32`) | `distanceReset.cpp:45-46` | Biggest difference |
|---|---|---|---|
| Front | (-4.27, 0) | (0.25, 7.88) | 7.9 in |
| Right | (4.53, 0) | (4.55, 3.5) | 3.5 in |
| Left | (-4.53, 0) | (-4.75, -0.5) | 0.5 in |

With the front value, MCL would misjudge the distance to the wall ahead by almost 8 inches. A comment in `distanceReset.cpp` says only the front "forward" and right "right" values were measured. Measure the rest, including the back sensor, and keep one shared set of numbers.

**3. `test()` runs at the start of driver control** (`main.cpp:119`). It resets the position and toggles the claw. The claw starts closed, so `test()` in autonomous opens it, and `test()` again in driver control closes it.

**4. `autoClamp()` needs to be in a loop.** In `test()` it checks once, straight after the claw is told to open, so it only works if something is already within 55 mm. In driver control, call it on every pass of the main loop. In an auton, call it repeatedly while driving toward the pin.

**5. Cascade settings only reach one of its three motors.** On a motor group, `set_brake_mode()` and `set_zero_position()` affect only the first motor (port 5) by default. Ports 6 and 10 keep their old brake mode and zero position. The `_all` versions affect every motor. Used at `autons.cpp:10, 80, 201, 202, 314, 315, 421, 424`.

**6. The cascade and toggle share port 10.** The configuration is taken as correct, but it has effects elsewhere: every `cascade.move_absolute()` also drives the toggle motor. In `skills()`, `toggle.move(-127)` spins port 10 for 375 ms just before a cascade move, so that motor starts from a different position than ports 5 and 6.

**7. Setting the position can collide with tracking.** `chassis.setPose()` clears and rebuilds the particle list while the tracking task may be using it, and there is no lock (the mutexes are commented out at `odom.cpp:35-36`). This could cause an occasional crash or bad position that is hard to reproduce. `distanceReset()` calls `setPose()` too, so this can now happen in the middle of a routine.

### Medium priority

**8. `clawInit()` is never called.** It sets the cascade's zero position on all three motors, and `autoClamp()` relies on that to know when the cascade is at the bottom. Call it in `initialize()`, with the lift fully down.

**9. The driver code must work with the automatic lift.** When you add cascade buttons, don't call `cascade.move(0)` while `clawLiftActive()` is true, or the lift after a clamp will be cancelled. Use `clawToggle()` for the claw button instead of `claw.toggle()`; otherwise the claw may close again right after the driver opens it. `7405B/src/main.cpp` has a working example.

**10. A failed IMU calibration would break the heading.** The fallback compares the vertical tracking wheel (offset 5.5) with the right drive motors (offset 5.45) and divides by the difference, 0.05 (`odom.cpp:174-175`). Tiny differences would become huge heading changes.

**11. Some position resets don't last.** `chassis.setPose(Pose)` and `resetLocalPosition()` don't move the particles, so x and y return to the old values on the next update. Use `setPose(x, y, theta)`. Nothing calls the other two today.

### Low priority

- **`distance_offset()` would print nonsense** (`distanceReset.cpp:25-30`). It prints whole numbers using `%.2f`; use `%d`. Nothing calls it today.
- **Negative speed:** `cascade.move_absolute(100, -127)` and similar (`autons.cpp:220, 244, 336, 360`). The second value is a maximum speed in RPM, and the target position sets the direction. Use a positive number.
- **Speed limit not kept:** within 7.5 inches of a target, `moveToPoint` raises the limit to at least 60, so `.maxSpeed = 10` at `autons.cpp:104` won't hold.
- **"OLD" position on the LCD:** starts at (-48, -48) and ignores `setPose()`, so it can't be compared directly with the MCL position.
- **MCL ignores field objects:** it only knows about walls. A goal, pin or robot in front of a sensor looks like a wrong wall distance.
- **Speed estimates:** they assume exactly 10 ms per update, but the real time is 10 ms plus the calculation time.

## Leftovers to clean up

None of these cause an error today.

- **Declared but not defined; using one would cause a linker error:** `left_distance_offset` and `front_left_distance_offset` in `devices.h`; `right()`, `right9ball()`, `left()`, `fiveInch()` and `distanceResetLeft()` in `autons.h`.
- **Don't uncomment `devices.cpp:9`.** `left_distance` is now defined at line 18, so it would be defined twice.
- **Unused devices:** `cascadeDown` and `potentiometer`.
- **`distanceReset.cpp`:** `#pragma once` belongs only in header files (harmless compiler warning), and `on_center_button()` is unused.

## Suggested order of fixes

1. Add `#include "claw.h"` to `autons.cpp`.
2. Keep `intake.cpp` out of the build for now, and remove `intake.initialize()` from `main.cpp`.
3. Remove the old device code from `opcontrol()`, along with the call to `test()`.
4. Add driver controls for the cascade, claw, toggle and roof toggle, with `autoClamp()` in the loop and `clawInit()` in `initialize()`. **The project should build at this point.**
5. Measure the distance sensor positions and use the same numbers in both files.
6. Choose one coordinate system and convert `distanceReset()` and the autons to it.
7. Use the `_all` functions for the cascade, and protect the particle list with a mutex.
