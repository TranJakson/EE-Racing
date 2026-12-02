#pragma once

#include <stdint.h>
#include "CompetitionTypes.h"

enum class MazeRunnerState : uint8_t {
    FOLLOW = 0,
    ADVANCE_TO_RIGHT,
    PIVOT_RIGHT,
    ENTER_CORRIDOR,
    FRONT_DECISION,
    PIVOT_LEFT,
    PIVOT_AROUND,
    RECOVER_BACK,
    RECOVER_PIVOT,
    FAULT
};

class RightWallMazeRunner {
public:
    RightWallMazeRunner();

    void reset(uint32_t nowMs, const EncoderSnapshot& enc);
    MotorCommand update(uint32_t nowMs, const EncoderSnapshot& enc, const ToFReadings& tof);

    MazeRunnerState getState() const { return state_; }
    uint8_t getRecoveryCount() const { return recoveryCount_; }

private:
    MazeRunnerState state_ = MazeRunnerState::FOLLOW;

    // Sub-state baselines
    uint32_t stateEnterMs_ = 0;
    EncoderSnapshot stateStartEnc_{};
    int32_t straightRefDiff_ = 0;

    // Wall-following memory
    bool    seenRightWall_ = false;
    bool    inhibitRightOpen_ = false;
    uint8_t rightOpenCount_ = 0;
    float   prevWallErr_ = 0.0f;
    bool    hasPrevWallErr_ = false;
    uint32_t lastUpdateMs_ = 0;

    // Pivot state
    float prevTurnErr_ = 0.0f;

    // Stall monitor
    uint32_t stallCheckMs_ = 0;
    EncoderSnapshot stallCheckEnc_{};
    uint8_t recoveryCount_ = 0;
    float   recoverPivotDeg_ = 0.0f;

    void enterState(MazeRunnerState next, uint32_t nowMs, const EncoderSnapshot& enc);
    bool isRightWall(const ToFReadings& tof) const;
    bool isRightOpen(const ToFReadings& tof) const;
    bool isLeftWall(const ToFReadings& tof) const;
    bool isFrontBlocked(const ToFReadings& tof) const;
    bool isFrontEmergency(const ToFReadings& tof) const;

    MotorCommand driveStraightHeading(const EncoderSnapshot& enc, int basePwm) const;
    MotorCommand stepPivot(uint32_t nowMs, const EncoderSnapshot& enc, float angleDeg, bool& done, bool& timedOut);
    bool checkWheelStall(uint32_t nowMs, const EncoderSnapshot& enc, const MotorCommand& cmd);
    void startRecovery(uint32_t nowMs, const EncoderSnapshot& enc, const ToFReadings& tof);
};
