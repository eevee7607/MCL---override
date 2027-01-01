// TEMPORARY TEST - delete this file and the two marked blocks in main.cpp when finished.
//
// Checks that setPose(), getPose() and the tracking task share the position safely.
// The robot must stay still. Hold X + UP on the controller while driver control starts.
// Takes about a minute. Results go to the brain screen (lines 5-7) and the PROS terminal.
//
//   Part 1: MCL paused. Set a pose, then check x, y and heading come back.
//   Part 2: the same with MCL running, so resampling is tested too.
//   Part 3: two tasks call setPose() at the same time.
//   Part 4: setPose(Pose) and resetLocalPosition() also move the particles.
// During parts 1-3, two more tasks keep reading the pose and check that they never see a mix of
// the old and new pose. This task watches the others, and reports any that stop making progress.

#include "main.h"
#include "devices.h"
#include "lemlib/chassis/odom.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

extern std::uint32_t updateStartTime; // in odom.cpp, changes on every tracking update

namespace {
constexpr int SETS_PER_PART = 300;
constexpr float XY_TOLERANCE_PAUSED = 1.0f; // in, allows for particle noise
constexpr float XY_TOLERANCE_MCL = 3.5f;    // in, new particles start up to 2 in away on each axis
constexpr float HEADING_TOLERANCE = 1.0f;   // deg
constexpr std::uint32_t STALL_MS = 500;     // no progress for this long counts as a deadlock

// Far apart in x, y and heading, so a mix of the two is easy to spot
const lemlib::Pose POSE_A(24, -30, 90);
const lemlib::Pose POSE_B(-30, 24, -90);

enum Id { MAIN, WRITER2, READER1, READER2, TASK_COUNT };
const char* const NAMES[TASK_COUNT] = {"main test", "second writer", "reader 1", "reader 2"};
std::atomic<std::uint32_t> beats[TASK_COUNT]; // goes up whenever that task makes progress
std::atomic<bool> finished[TASK_COUNT];

std::atomic<bool> readersOn {true};
std::atomic<bool> writer2On {false};
std::atomic<int> part {0};
std::atomic<int> checks {0};
std::atomic<int> failures {0};
std::atomic<std::uint32_t> slowestGet {0}; // us
std::atomic<std::uint32_t> slowestSet {0}; // us

void keepMax(std::atomic<std::uint32_t>& slowest, std::uint32_t value) {
    std::uint32_t old = slowest;
    while (value > old && !slowest.compare_exchange_weak(old, value)) {}
}

lemlib::Pose timedGet() {
    const std::uint32_t start = pros::micros();
    const lemlib::Pose pose = chassis.getPose();
    keepMax(slowestGet, pros::micros() - start);
    return pose;
}

void timedSet(const lemlib::Pose& pose) {
    const std::uint32_t start = pros::micros();
    chassis.setPose(pose.x, pose.y, pose.theta);
    keepMax(slowestSet, pros::micros() - start);
}

// Written so that NaN never matches
bool matches(const lemlib::Pose& got, const lemlib::Pose& want, float xyTolerance) {
    return std::fabs(got.x - want.x) <= xyTolerance && std::fabs(got.y - want.y) <= xyTolerance &&
           std::fabs(got.theta - want.theta) <= HEADING_TOLERANCE;
}

void record(bool ok, const char* what, const lemlib::Pose& got) {
    checks++;
    if (ok) return;
    if (++failures <= 20) // don't flood the terminal
        printf("FAIL part %d, %s: got (%.2f, %.2f, %.2f)\n", part.load(), what, got.x, got.y, got.theta);
}

void expectPose(const lemlib::Pose& want, float xyTolerance, const char* what) {
    const lemlib::Pose got = timedGet();
    record(matches(got, want, xyTolerance), what, got);
    beats[MAIN]++;
}

void readerLoop(Id id, int delayMs) {
    while (readersOn) {
        const lemlib::Pose got = timedGet();
        record(matches(got, POSE_A, XY_TOLERANCE_MCL) || matches(got, POSE_B, XY_TOLERANCE_MCL),
               "reader saw a pose that was never set", got);
        // use the other locked functions too, so a deadlock in any of them shows up
        const lemlib::Pose speed = lemlib::getSpeed();
        const lemlib::Pose future = chassis.getPose().theta > 0 ? lemlib::estimatePose(0.01f) : lemlib::getLocalSpeed();
        const lemlib::Pose old = lemlib::getOldPose();
        record(std::isfinite(speed.x + speed.y + speed.theta), "getSpeed() is not a number", speed);
        record(std::isfinite(future.x + future.y + future.theta), "estimatePose()/getLocalSpeed() is not a number", future);
        record(std::isfinite(old.x + old.y + old.theta), "getOldPose() is not a number", old);
        beats[id]++;
        pros::delay(delayMs);
    }
    finished[id] = true;
}

void writer2Loop() {
    for (int i = 0; readersOn; i++) {
        if (writer2On) timedSet(i % 2 ? POSE_A : POSE_B);
        beats[WRITER2]++;
        pros::delay(1 + i % 7);
    }
    finished[WRITER2] = true;
}

void setAndCheck(float xyTolerance) {
    for (int i = 0; i < SETS_PER_PART; i++) {
        const lemlib::Pose& want = i % 2 ? POSE_A : POSE_B;
        timedSet(want);
        expectPose(want, xyTolerance, "straight after setPose()");
        // the varying delay moves the next setPose() to a different point in the tracking cycle
        pros::delay(i % 16);
        expectPose(want, xyTolerance, "shortly after setPose()");
        pros::delay(25); // at least one whole tracking update
        expectPose(want, xyTolerance, "after a tracking update");
    }
}

void mainTest() {
    part = 1;
    lemlib::toggleMCL(); // pause
    pros::delay(50);
    setAndCheck(XY_TOLERANCE_PAUSED);
    lemlib::toggleMCL(); // resume

    part = 2;
    setAndCheck(XY_TOLERANCE_MCL);

    part = 3; // the readers do the checking here, because either writer may have been last
    writer2On = true;
    for (int i = 0; i < SETS_PER_PART * 4; i++) {
        timedSet(i % 2 ? POSE_A : POSE_B);
        beats[MAIN]++;
        pros::delay(1 + i % 11);
    }

    readersOn = false; // part 4 uses a pose that the readers would report as wrong
    while (!finished[WRITER2] || !finished[READER1] || !finished[READER2]) {
        beats[MAIN]++;
        pros::delay(5);
    }

    part = 4;
    for (int i = 0; i < 20; i++) {
        chassis.setPose(i % 2 ? POSE_A : POSE_B);
        pros::delay(30);
        expectPose(i % 2 ? POSE_A : POSE_B, XY_TOLERANCE_MCL, "after setPose(Pose)");
        chassis.resetLocalPosition();
        pros::delay(30);
        expectPose(lemlib::Pose(0, 0, i % 2 ? 90 : -90), XY_TOLERANCE_MCL, "after resetLocalPosition()");
    }
    finished[MAIN] = true;
}
} // namespace

void runOdomLockTest() {
    printf("\n=== odom lock test: keep the robot still ===\n");
    const lemlib::Pose original = chassis.getPose();
    chassis.setPose(POSE_A.x, POSE_A.y, POSE_A.theta); // so the readers start from a known pose
    pros::delay(50);

    pros::Task reader1([] { readerLoop(READER1, 1); }, "test reader 1");
    pros::Task reader2([] { readerLoop(READER2, 3); }, "test reader 2");
    pros::Task writer2([] { writer2Loop(); }, "test writer 2");
    pros::Task mainTask([] { mainTest(); }, "test main");

    // From here this task must not touch the pose, so that it can still report if the lock is stuck
    std::uint32_t lastBeat[TASK_COUNT] = {};
    std::uint32_t lastProgress[TASK_COUNT];
    for (auto& t : lastProgress) t = pros::millis();
    std::uint32_t lastUpdate = updateStartTime;
    std::uint32_t lastUpdateProgress = pros::millis();
    std::uint32_t longestUpdateGap = 0; // us
    const char* stuck = nullptr;

    for (int i = 0; !finished[MAIN] && stuck == nullptr; i++) {
        pros::delay(2);
        const std::uint32_t now = pros::millis();

        const std::uint32_t update = updateStartTime;
        if (update != lastUpdate) {
            longestUpdateGap = std::max(longestUpdateGap, update - lastUpdate);
            lastUpdate = update;
            lastUpdateProgress = now;
        } else if (now - lastUpdateProgress > STALL_MS) stuck = "tracking task";

        for (int t = 0; t < TASK_COUNT; t++) {
            const std::uint32_t beat = beats[t];
            if (beat != lastBeat[t] || finished[t]) {
                lastBeat[t] = beat;
                lastProgress[t] = now;
            } else if (now - lastProgress[t] > STALL_MS) stuck = NAMES[t];
        }
        if (i % 100 == 0) pros::lcd::print(5, "Lock test part %d/4, failures: %d", part.load(), failures.load());
    }

    if (stuck == nullptr) chassis.setPose(original.x, original.y, original.theta);

    const bool passed = stuck == nullptr && failures == 0;
    printf("checks: %d, failures: %d\n", checks.load(), failures.load());
    printf("slowest getPose: %lu us, slowest setPose: %lu us, longest gap between tracking updates: %lu us\n",
           (unsigned long)slowestGet, (unsigned long)slowestSet, (unsigned long)longestUpdateGap);
    if (stuck != nullptr) printf("DEADLOCK: %s made no progress for %lu ms\n", stuck, (unsigned long)STALL_MS);
    printf("=== %s ===\n", passed ? "PASSED" : "FAILED");

    pros::lcd::print(5, "LOCK TEST %s", passed ? "PASSED" : "FAILED");
    if (stuck != nullptr) pros::lcd::print(6, "Stuck: %s", stuck);
    else pros::lcd::print(6, "Checks: %d Failures: %d", checks.load(), failures.load());
    pros::lcd::print(7, "Max us: get %lu set %lu gap %lu", (unsigned long)slowestGet, (unsigned long)slowestSet,
                     (unsigned long)longestUpdateGap);
}
