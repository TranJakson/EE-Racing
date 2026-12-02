#pragma once

#include <stdint.h>
#include "CompetitionTypes.h"

enum class LineFollowerState : uint8_t {
    TRACKING = 0,
    GAP_BRIDGE,
    SHARP_TURN_SEARCH,
    FINISH_CONFIRM,
    FINISHED,
    LOST_STOP
};

enum class LossHint : uint8_t {
    UNKNOWN = 0,
    CENTER,
    LEFT,
    RIGHT
};

class LineFollower {
public:
    LineFollower();

    void reset(uint32_t nowMs, const EncoderSnapshot& enc);
    MotorCommand update(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask);

    LineFollowerState getState() const { return state_; }
    LossHint getLossHint() const { return lossHint_; }
    bool isFinishArmed() const { return finishArmed_; }
    bool isFinished() const { return state_ == LineFollowerState::FINISHED; }

    // Pure weighted error helper for unit testing: returns false if mask is 0x00 or 0x1F
    static bool computeWeightedError(uint8_t mask, float& outError);
    static bool isCenteredMask(uint8_t mask);

private:
    LineFollowerState state_ = LineFollowerState::TRACKING;
    LossHint lossHint_ = LossHint::CENTER;

    // PID state
    float prevError_ = 0.0f;
    float integral_  = 0.0f;
    float filteredD_ = 0.0f;
    bool  pidSeeded_ = false;
    uint32_t lastUpdateMs_ = 0;

    // Outer-sensor dwell detector (for tight 90-deg / acute corners)
    uint8_t  outerDwellMask_ = 0;
    uint32_t outerDwellStartMs_ = 0;

    // Sub-state baselines
    uint32_t stateEnterMs_ = 0;
    EncoderSnapshot stateStartEnc_{};
    int8_t  searchSign_ = 1; // +1 = right, -1 = left
    uint8_t reacquireCount_ = 0;

    // Finish arming (prevents false finish right after start black pad)
    EncoderSnapshot trackEntryEnc_{};
    uint32_t nonBlackSinceMs_ = 0;
    bool     nonBlackTracking_ = false;
    bool     finishArmed_ = false;

    void enterState(LineFollowerState next, uint32_t nowMs, const EncoderSnapshot& enc);
    void resetPid();
    void updateFinishArming(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask);
    void updateLossHint(uint8_t mask);
    MotorCommand stepTracking(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask, float dtSec);
};
