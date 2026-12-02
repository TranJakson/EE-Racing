#include <unity.h>
#include <math.h>
#include "config.h"
#include "CompetitionTypes.h"
#include "LineSensors.h"
#include "RightWallMazeRunner.h"
#include "LineFollower.h"
#include "CompetitionController.h"

// Include implementations directly for native unit tests (test_build_src = no)
#include "LineSensors.cpp"
#include "RightWallMazeRunner.cpp"
#include "LineFollower.cpp"
#include "CompetitionController.cpp"

namespace {
int32_t mmToTicks(float mm) {
    return static_cast<int32_t>(mm * TICKS_PER_MM + 0.5f);
}

int32_t degToRotTicks(float deg) {
    const float arcMm = 3.14159265f * TRACK_WIDTH_MM * (deg / 360.0f);
    return static_cast<int32_t>(arcMm * TICKS_PER_MM * TURN_SCALE_FACTOR + 0.5f);
}
} // namespace

void setUp() {}
void tearDown() {}

// ============================================================================
// 1. RIGHT-WALL MAZE RUNNER TESTS
// ============================================================================
void test_maze_right_wall_steering_signs() {
    RightWallMazeRunner runner;
    EncoderSnapshot enc{0, 0};
    runner.reset(0, enc);

    // Too close to right wall (40mm < 65mm target) -> must steer LEFT (leftPwm < rightPwm)
    ToFReadings closeRight{200, 400, 40, true, true, true};
    MotorCommand cmd1 = runner.update(20, enc, closeRight);
    TEST_ASSERT_FALSE(cmd1.brake);
    TEST_ASSERT_TRUE(cmd1.leftPwm < cmd1.rightPwm);

    // Too far from right wall (100mm > 65mm target) -> must steer RIGHT (leftPwm > rightPwm)
    enc.leftTicks += 30;
    enc.rightTicks += 30;
    ToFReadings farRight{200, 400, 100, true, true, true};
    MotorCommand cmd2 = runner.update(40, enc, farRight);
    TEST_ASSERT_FALSE(cmd2.brake);
    TEST_ASSERT_TRUE(cmd2.leftPwm > cmd2.rightPwm);
}

void test_maze_right_opening_triggers_advance_and_pivot_right() {
    RightWallMazeRunner runner;
    EncoderSnapshot enc{0, 0};
    runner.reset(0, enc);

    // First see a right wall
    ToFReadings wallR{300, 400, 65, true, true, true};
    runner.update(20, enc, wallR);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::FOLLOW),
                            static_cast<uint8_t>(runner.getState()));

    // Now right side opens for MAZE_RIGHT_OPEN_SAMPLES consecutive reads
    ToFReadings openR{300, 400, 260, true, true, true};
    uint32_t t = 40;
    for (uint8_t i = 0; i < MAZE_RIGHT_OPEN_SAMPLES; ++i) {
        enc.leftTicks += 20;
        enc.rightTicks += 20;
        runner.update(t, enc, openR);
        t += 20;
    }
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::ADVANCE_TO_RIGHT),
                            static_cast<uint8_t>(runner.getState()));

    // Advance MAZE_ADVANCE_BEFORE_RIGHT_MM -> transitions to PIVOT_RIGHT
    enc.leftTicks  += mmToTicks(MAZE_ADVANCE_BEFORE_RIGHT_MM + 5.0f);
    enc.rightTicks += mmToTicks(MAZE_ADVANCE_BEFORE_RIGHT_MM + 5.0f);
    runner.update(t + 20, enc, openR);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::PIVOT_RIGHT),
                            static_cast<uint8_t>(runner.getState()));

    // Verify pivot right motor command: left > 0, right < 0
    MotorCommand pivotCmd = runner.update(t + 40, enc, openR);
    TEST_ASSERT_TRUE(pivotCmd.leftPwm > 0);
    TEST_ASSERT_TRUE(pivotCmd.rightPwm < 0);

    // Complete 90-deg CW rotation -> enters ENTER_CORRIDOR
    const int32_t rot = degToRotTicks(91.0f);
    enc.leftTicks  += rot;
    enc.rightTicks -= rot;
    runner.update(t + 60, enc, openR);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::ENTER_CORRIDOR),
                            static_cast<uint8_t>(runner.getState()));
}

void test_maze_dead_end_executes_180_uturn() {
    RightWallMazeRunner runner;
    EncoderSnapshot enc{0, 0};
    runner.reset(0, enc);

    // Dead end: Left wall (60mm), Front wall (80mm), Right wall (60mm)
    ToFReadings deadEnd{60, 80, 60, true, true, true};
    MotorCommand c1 = runner.update(20, enc, deadEnd);
    TEST_ASSERT_TRUE(c1.brake);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::FRONT_DECISION),
                            static_cast<uint8_t>(runner.getState()));

    // After 50ms settle -> should choose PIVOT_AROUND (180 deg)
    runner.update(80, enc, deadEnd);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::PIVOT_AROUND),
                            static_cast<uint8_t>(runner.getState()));

    // Complete 180 deg rotation -> back to FOLLOW
    const int32_t rot180 = degToRotTicks(181.0f);
    enc.leftTicks  += rot180;
    enc.rightTicks -= rot180;
    runner.update(150, enc, deadEnd);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::FOLLOW),
                            static_cast<uint8_t>(runner.getState()));
}

void test_maze_front_and_right_blocked_turns_left_90() {
    RightWallMazeRunner runner;
    EncoderSnapshot enc{0, 0};
    runner.reset(0, enc);

    // Left open (300mm), Front blocked (80mm), Right blocked (60mm)
    ToFReadings leftTurn{300, 80, 60, true, true, true};
    runner.update(20, enc, leftTurn);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::FRONT_DECISION),
                            static_cast<uint8_t>(runner.getState()));

    runner.update(80, enc, leftTurn);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::PIVOT_LEFT),
                            static_cast<uint8_t>(runner.getState()));

    MotorCommand pivotCmd = runner.update(100, enc, leftTurn);
    TEST_ASSERT_TRUE(pivotCmd.leftPwm < 0);
    TEST_ASSERT_TRUE(pivotCmd.rightPwm > 0);
}

void test_maze_corner_stall_triggers_backup_recovery() {
    RightWallMazeRunner runner;
    EncoderSnapshot enc{0, 0};
    runner.reset(0, enc);

    ToFReadings corr{200, 400, 65, true, true, true};
    // Wheels do not move for MAZE_STALL_WINDOW_MS -> stall recovery triggers
    runner.update(100, enc, corr);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::FOLLOW),
                            static_cast<uint8_t>(runner.getState()));

    MotorCommand c = runner.update(MAZE_STALL_WINDOW_MS + 20, enc, corr);
    TEST_ASSERT_TRUE(c.brake);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(MazeRunnerState::RECOVER_BACK),
                            static_cast<uint8_t>(runner.getState()));
    TEST_ASSERT_EQUAL_UINT8(1, runner.getRecoveryCount());
}

// ============================================================================
// 2. LINE FOLLOWER TESTS (S-curves, 90/Acute turns, Dashed line, Finish pad)
// ============================================================================
void test_line_weighted_error_and_pid_steering() {
    float err = 0.0f;
    TEST_ASSERT_TRUE(LineFollower::computeWeightedError(0x04, err));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, err);

    TEST_ASSERT_TRUE(LineFollower::computeWeightedError(0x10, err));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, err);

    TEST_ASSERT_TRUE(LineFollower::computeWeightedError(0x01, err));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.0f, err);

    TEST_ASSERT_FALSE(LineFollower::computeWeightedError(0x00, err));
    TEST_ASSERT_FALSE(LineFollower::computeWeightedError(0x1F, err));

    LineFollower lf;
    EncoderSnapshot enc{0, 0};
    lf.reset(0, enc);

    // Line on right (R1=0x08) -> steer RIGHT (leftPwm > rightPwm)
    MotorCommand cmdR = lf.update(10, enc, 0x08);
    TEST_ASSERT_TRUE(cmdR.leftPwm > cmdR.rightPwm);

    // Line on left (L1=0x02) -> steer LEFT (leftPwm < rightPwm)
    MotorCommand cmdL = lf.update(20, enc, 0x02);
    TEST_ASSERT_TRUE(cmdL.leftPwm < cmdL.rightPwm);
}

void test_line_dashed_gap_bridge_vs_sharp_turn() {
    LineFollower lf;
    EncoderSnapshot enc{0, 0};
    lf.reset(0, enc);

    // 1. Sequence: outer right (0x10) -> centered (0x04) -> all-white (0x00)
    // Centered sample clears corner cue, so all-white enters GAP_BRIDGE (dashed line)!
    lf.update(5,  enc, 0x10);
    lf.update(10, enc, 0x04);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LossHint::CENTER),
                            static_cast<uint8_t>(lf.getLossHint()));

    MotorCommand gapCmd = lf.update(15, enc, 0x00);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LineFollowerState::GAP_BRIDGE),
                            static_cast<uint8_t>(lf.getState()));
    TEST_ASSERT_TRUE(gapCmd.leftPwm > 0 && gapCmd.rightPwm > 0);

    // Advance 50mm straight across white gap, then hit next dash (0x04) -> resumes TRACKING
    enc.leftTicks  += mmToTicks(50.0f);
    enc.rightTicks += mmToTicks(50.0f);
    lf.update(100, enc, 0x04);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LineFollowerState::TRACKING),
                            static_cast<uint8_t>(lf.getState()));

    // 2. Now hit a sharp acute/90-deg right turn: 0x10 -> 0x00 -> enters SHARP_TURN_SEARCH (CW)
    lf.update(105, enc, 0x10);
    MotorCommand searchCmd = lf.update(110, enc, 0x00);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LineFollowerState::SHARP_TURN_SEARCH),
                            static_cast<uint8_t>(lf.getState()));
    TEST_ASSERT_TRUE(searchCmd.leftPwm > 0);
    TEST_ASSERT_TRUE(searchCmd.rightPwm < 0);

    // Rotate 95 deg CW and see 3 centered samples -> resumes TRACKING
    const int32_t rot = degToRotTicks(95.0f);
    enc.leftTicks  += rot;
    enc.rightTicks -= rot;
    lf.update(200, enc, 0x04);
    lf.update(205, enc, 0x04);
    lf.update(210, enc, 0x04);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LineFollowerState::TRACKING),
                            static_cast<uint8_t>(lf.getState()));
}

void test_line_finish_arming_and_confirm() {
    LineFollower lf;
    EncoderSnapshot enc{0, 0};
    lf.reset(0, enc);

    // Immediately seeing all-black (0x1F) before traveling FINISH_ARM_MIN_MM must NOT finish!
    for (uint32_t t = 10; t <= 200; t += 10) {
        enc.leftTicks  += mmToTicks(2.0f);
        enc.rightTicks += mmToTicks(2.0f);
        lf.update(t, enc, 0x1F);
    }
    TEST_ASSERT_FALSE(lf.isFinishArmed());
    TEST_ASSERT_FALSE(lf.isFinished());

    // Travel > FINISH_ARM_MIN_MM on normal line for > FINISH_ARM_NONBLACK_MS -> finish arms
    uint32_t t = 220;
    for (int i = 0; i < 30; ++i) {
        enc.leftTicks  += mmToTicks(8.0f);
        enc.rightTicks += mmToTicks(8.0f);
        lf.update(t, enc, 0x04);
        t += 10;
    }
    TEST_ASSERT_TRUE(lf.isFinishArmed());

    // Enter finish square (0x1F) and hold for FINISH_CONFIRM_MS + FINISH_CONFIRM_MIN_MM
    lf.update(t, enc, 0x1F);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(LineFollowerState::FINISH_CONFIRM),
                            static_cast<uint8_t>(lf.getState()));

    enc.leftTicks  += mmToTicks(FINISH_CONFIRM_MIN_MM + 5.0f);
    enc.rightTicks += mmToTicks(FINISH_CONFIRM_MIN_MM + 5.0f);
    MotorCommand stopCmd = lf.update(t + FINISH_CONFIRM_MS + 10, enc, 0x1F);

    TEST_ASSERT_TRUE(lf.isFinished());
    TEST_ASSERT_TRUE(stopCmd.brake);
    TEST_ASSERT_EQUAL_INT16(0, stopCmd.leftPwm);
    TEST_ASSERT_EQUAL_INT16(0, stopCmd.rightPwm);
}

// ============================================================================
// 3. FULL COMPETITION FLOW: MAZE -> EXIT BLACK SQUARE -> LINE -> FINISH STOP
// ============================================================================
void test_full_competition_maze_to_pad_to_line_to_finish() {
    CompetitionController comp;
    CompetitionInput in{};
    in.nowMs = 0;
    in.enc   = {0, 0};
    in.tof   = {200, 400, 65, true, true, true};
    in.lineMask = 0x00;

    comp.startFullRun(in.nowMs, in.enc);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CompetitionState::MAZE_SOLVE),
                            static_cast<uint8_t>(comp.getState()));

    // 1. Exit maze onto large black square (0x1F held for EXIT_PAD_CONFIRM_MS)
    in.lineMask = 0x1F;
    in.nowMs = 100;
    comp.update(in);
    in.enc.leftTicks  += 30;
    in.enc.rightTicks += 30;
    in.nowMs = 100 + EXIT_PAD_CONFIRM_MS + 5;
    MotorCommand padBrake = comp.update(in);
    TEST_ASSERT_TRUE(padBrake.brake);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CompetitionState::EXIT_PAD_CROSS),
                            static_cast<uint8_t>(comp.getState()));

    // 2. Drive straight across black square (> EXIT_PAD_MIN_MM), leave 0x1F, acquire line (0x04)
    in.nowMs += 50;
    in.enc.leftTicks  += mmToTicks(EXIT_PAD_MIN_MM + 10.0f);
    in.enc.rightTicks += mmToTicks(EXIT_PAD_MIN_MM + 10.0f);
    in.lineMask = 0x04;
    comp.update(in);

    in.nowMs += EXIT_PAD_LINE_CONFIRM_MS + 5;
    in.enc.leftTicks  += mmToTicks(5.0f);
    in.enc.rightTicks += mmToTicks(5.0f);
    comp.update(in);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CompetitionState::LINE_FOLLOW),
                            static_cast<uint8_t>(comp.getState()));

    // 3. Follow line past arming distance, then hit Finish black square
    for (int i = 0; i < 30; ++i) {
        in.nowMs += 10;
        in.enc.leftTicks  += mmToTicks(8.0f);
        in.enc.rightTicks += mmToTicks(8.0f);
        in.lineMask = 0x04;
        comp.update(in);
    }

    // Enter finish square
    in.nowMs += 10;
    in.lineMask = 0x1F;
    comp.update(in);

    in.nowMs += FINISH_CONFIRM_MS + 10;
    in.enc.leftTicks  += mmToTicks(FINISH_CONFIRM_MIN_MM + 5.0f);
    in.enc.rightTicks += mmToTicks(FINISH_CONFIRM_MIN_MM + 5.0f);
    MotorCommand finishCmd = comp.update(in);

    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(CompetitionState::FINISHED),
                            static_cast<uint8_t>(comp.getState()));
    TEST_ASSERT_TRUE(finishCmd.brake);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_maze_right_wall_steering_signs);
    RUN_TEST(test_maze_right_opening_triggers_advance_and_pivot_right);
    RUN_TEST(test_maze_dead_end_executes_180_uturn);
    RUN_TEST(test_maze_front_and_right_blocked_turns_left_90);
    RUN_TEST(test_maze_corner_stall_triggers_backup_recovery);
    RUN_TEST(test_line_weighted_error_and_pid_steering);
    RUN_TEST(test_line_dashed_gap_bridge_vs_sharp_turn);
    RUN_TEST(test_line_finish_arming_and_confirm);
    RUN_TEST(test_full_competition_maze_to_pad_to_line_to_finish);
    return UNITY_END();
}
