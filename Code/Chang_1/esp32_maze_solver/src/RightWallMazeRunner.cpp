#include "RightWallMazeRunner.h"
#include "config.h"
#include <math.h>
#include <stdlib.h>

namespace {
constexpr float MAZE_PI_F = 3.14159265f;
} // namespace

using comp_util::clampFloat;
using comp_util::clampInt;

RightWallMazeRunner::RightWallMazeRunner() = default;

void RightWallMazeRunner::reset(uint32_t nowMs, const EncoderSnapshot& enc) {
    seenRightWall_    = false;
    inhibitRightOpen_ = false;
    rightOpenCount_   = 0;
    prevWallErr_      = 0.0f;
    hasPrevWallErr_   = false;
    lastUpdateMs_     = nowMs;
    recoveryCount_    = 0;
    recoverPivotDeg_  = MAZE_RECOVER_PIVOT_DEG;
    enterState(MazeRunnerState::FOLLOW, nowMs, enc);
}

void RightWallMazeRunner::enterState(MazeRunnerState next, uint32_t nowMs, const EncoderSnapshot& enc) {
    state_           = next;
    stateEnterMs_    = nowMs;
    stateStartEnc_   = enc;
    straightRefDiff_ = enc.leftTicks - enc.rightTicks;
    hasPrevWallErr_  = false;
    prevWallErr_     = 0.0f;
    prevTurnErr_     = 0.0f;
    stallCheckMs_    = nowMs;
    stallCheckEnc_   = enc;
}

bool RightWallMazeRunner::isRightWall(const ToFReadings& tof) const {
    return tof.rightValid && tof.rightMm <= MAZE_RIGHT_WALL_MAX_MM;
}

bool RightWallMazeRunner::isRightOpen(const ToFReadings& tof) const {
    // Open if sensor reports distance >= threshold, or out-of-range (TOF_MAX_VALID_MM)
    return (!tof.rightValid && tof.rightMm >= TOF_MAX_VALID_MM) ||
           (tof.rightValid && tof.rightMm >= MAZE_RIGHT_OPEN_MIN_MM);
}

bool RightWallMazeRunner::isLeftWall(const ToFReadings& tof) const {
    return tof.leftValid && tof.leftMm <= MAZE_LEFT_WALL_MAX_MM;
}

bool RightWallMazeRunner::isFrontBlocked(const ToFReadings& tof) const {
    return tof.frontValid && tof.frontMm <= MAZE_FRONT_TURN_MM;
}

bool RightWallMazeRunner::isFrontEmergency(const ToFReadings& tof) const {
    return tof.frontValid && tof.frontMm <= MAZE_FRONT_EMERGENCY_MM;
}

MotorCommand RightWallMazeRunner::driveStraightHeading(const EncoderSnapshot& enc, int basePwm) const {
    const int32_t errTicks = (enc.leftTicks - enc.rightTicks) - straightRefDiff_;
    const int corr = clampInt(static_cast<int>(MAZE_KP_HEADING * static_cast<float>(errTicks)), -45, 45);
    const int l = clampInt(basePwm - corr, -MAX_PWM, MAX_PWM);
    const int r = clampInt(basePwm + corr, -MAX_PWM, MAX_PWM);
    return {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
}

MotorCommand RightWallMazeRunner::stepPivot(uint32_t nowMs, const EncoderSnapshot& enc,
                                            float angleDeg, bool& done, bool& timedOut) {
    done = false;
    timedOut = false;

    const float absAngle = fabsf(angleDeg);
    if (absAngle < 1.0f) {
        done = true;
        return {0, 0, true};
    }

    const uint32_t timeoutMs = (absAngle > 120.0f) ? 2200UL : 1400UL;
    if (nowMs - stateEnterMs_ > timeoutMs) {
        timedOut = true;
        return {0, 0, true};
    }

    const int dirSign = (angleDeg > 0.0f) ? 1 : -1;
    const float arcMm = MAZE_PI_F * TRACK_WIDTH_MM * (absAngle / 360.0f);
    const int32_t targetRotTicks = static_cast<int32_t>(arcMm * TICKS_PER_MM * TURN_SCALE_FACTOR + 0.5f);

    const int32_t dL = enc.leftTicks  - stateStartEnc_.leftTicks;
    const int32_t dR = enc.rightTicks - stateStartEnc_.rightTicks;
    const int32_t rotTicks = (dirSign > 0) ? ((dL - dR) / 2) : ((dR - dL) / 2);

    const float err = static_cast<float>(targetRotTicks - rotTicks);
    if (err <= 5.0f) {
        done = true;
        return {0, 0, true};
    }

    const float dErr = (prevTurnErr_ == 0.0f) ? 0.0f : (err - prevTurnErr_);
    prevTurnErr_ = err;

    const float pOut = KP_TURN * err + KD_TURN * dErr;
    const int turnPwm = clampInt(static_cast<int>(pOut), MIN_MOVE_PWM, MAZE_TURN_PWM);

    const int32_t sumTicks = dL + dR;
    const int centerCorr = clampInt(static_cast<int>(static_cast<float>(sumTicks) * KP_TURN_CENTER), -30, 30);

    const int l = clampInt(dirSign * turnPwm - centerCorr, -MAX_PWM, MAX_PWM);
    const int r = clampInt(-dirSign * turnPwm - centerCorr, -MAX_PWM, MAX_PWM);
    return {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
}

bool RightWallMazeRunner::checkWheelStall(uint32_t nowMs, const EncoderSnapshot& enc, const MotorCommand& cmd) {
    if (cmd.brake || (abs(cmd.leftPwm) < MIN_MOVE_PWM && abs(cmd.rightPwm) < MIN_MOVE_PWM)) {
        stallCheckMs_  = nowMs;
        stallCheckEnc_ = enc;
        return false;
    }

    if (nowMs - stallCheckMs_ < MAZE_STALL_WINDOW_MS) {
        return false;
    }

    const int32_t dL = enc.leftTicks  - stallCheckEnc_.leftTicks;
    const int32_t dR = enc.rightTicks - stallCheckEnc_.rightTicks;

    bool leftStalled  = false;
    bool rightStalled = false;

    if (cmd.leftPwm >= MIN_MOVE_PWM)       leftStalled  = (dL < MAZE_STALL_MIN_TICKS);
    else if (cmd.leftPwm <= -MIN_MOVE_PWM) leftStalled  = (dL > -MAZE_STALL_MIN_TICKS);

    if (cmd.rightPwm >= MIN_MOVE_PWM)       rightStalled = (dR < MAZE_STALL_MIN_TICKS);
    else if (cmd.rightPwm <= -MIN_MOVE_PWM) rightStalled = (dR > -MAZE_STALL_MIN_TICKS);

    stallCheckMs_  = nowMs;
    stallCheckEnc_ = enc;
    return leftStalled || rightStalled;
}

void RightWallMazeRunner::startRecovery(uint32_t nowMs, const EncoderSnapshot& enc, const ToFReadings& tof) {
    if (recoveryCount_ >= MAZE_MAX_RECOVERIES) {
        enterState(MazeRunnerState::FAULT, nowMs, enc);
        return;
    }
    ++recoveryCount_;

    // Pivot away from whichever side wall is closer
    if (tof.rightValid && (!tof.leftValid || tof.rightMm <= tof.leftMm)) {
        recoverPivotDeg_ = -MAZE_RECOVER_PIVOT_DEG; // Steer away from right wall (CCW)
    } else {
        recoverPivotDeg_ = MAZE_RECOVER_PIVOT_DEG;  // Steer away from left wall (CW)
    }
    enterState(MazeRunnerState::RECOVER_BACK, nowMs, enc);
}

MotorCommand RightWallMazeRunner::update(uint32_t nowMs, const EncoderSnapshot& enc, const ToFReadings& tof) {
    const float dtSec = (nowMs > lastUpdateMs_)
        ? clampFloat(static_cast<float>(nowMs - lastUpdateMs_) * 0.001f, 0.001f, 0.2f)
        : 0.01f;
    lastUpdateMs_ = nowMs;

    if (state_ == MazeRunnerState::FAULT) {
        return {0, 0, true};
    }

    // Track whether right wall is present
    const bool rWall = isRightWall(tof);
    const bool rOpen = isRightOpen(tof);
    const bool lWall = isLeftWall(tof);
    const bool fBlocked = isFrontBlocked(tof);

    if (rWall) {
        seenRightWall_    = true;
        inhibitRightOpen_ = false;
        rightOpenCount_   = 0;
    }

    MotorCommand cmd{0, 0, false};

    switch (state_) {
        case MazeRunnerState::FOLLOW: {
            // Priority 1: Front obstacle -> stop & decide Left vs Right vs U-turn
            if (fBlocked) {
                enterState(MazeRunnerState::FRONT_DECISION, nowMs, enc);
                return {0, 0, true};
            }

            // Priority 2: Right opening detected after having followed a right wall
            if (seenRightWall_ && !inhibitRightOpen_ && rOpen) {
                ++rightOpenCount_;
                if (rightOpenCount_ >= MAZE_RIGHT_OPEN_SAMPLES) {
                    rightOpenCount_ = 0;
                    enterState(MazeRunnerState::ADVANCE_TO_RIGHT, nowMs, enc);
                    return driveStraightHeading(enc, MAZE_SLOW_PWM);
                }
            } else {
                rightOpenCount_ = 0;
            }

            // Wall-following PD steering
            if (rWall) {
                // Positive wallErr => too close to right wall => steer LEFT (slow left, speed right)
                float wallErr = static_cast<float>(MAZE_TARGET_RIGHT_MM) - static_cast<float>(tof.rightMm);

                // If left wall is also very close (tight corridor), center between both walls
                if (lWall && (tof.leftMm + tof.rightMm) < static_cast<uint16_t>(MAZE_TARGET_RIGHT_MM * 2 + 20)) {
                    wallErr = 0.5f * (static_cast<float>(tof.leftMm) - static_cast<float>(tof.rightMm));
                }

                float dErr = hasPrevWallErr_ ? ((wallErr - prevWallErr_) / dtSec) : 0.0f;
                prevWallErr_    = wallErr;
                hasPrevWallErr_ = true;

                // Keep derivative bounded against VL53L0X noise spikes
                dErr = clampFloat(dErr, -250.0f, 250.0f);
                const float steer = MAZE_KP_WALL * wallErr + MAZE_KD_WALL * dErr * 0.05f;
                const int corr = clampInt(static_cast<int>(steer), -MAZE_CRUISE_PWM / 2, MAZE_CRUISE_PWM / 2);

                const int l = clampInt(MAZE_CRUISE_PWM - corr, MIN_MOVE_PWM, MAX_PWM);
                const int r = clampInt(MAZE_CRUISE_PWM + corr, MIN_MOVE_PWM, MAX_PWM);
                cmd = {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
                straightRefDiff_ = enc.leftTicks - enc.rightTicks;
            } else {
                // No right wall yet (or brief gap): drive straight slowly with encoder heading hold
                hasPrevWallErr_ = false;
                cmd = driveStraightHeading(enc, MAZE_SLOW_PWM);
            }
            break;
        }

        case MazeRunnerState::ADVANCE_TO_RIGHT: {
            if (isFrontEmergency(tof)) {
                enterState(MazeRunnerState::PIVOT_RIGHT, nowMs, enc);
                return {0, 0, true};
            }
            const int32_t avgDelta = ((enc.leftTicks - stateStartEnc_.leftTicks) +
                                      (enc.rightTicks - stateStartEnc_.rightTicks)) / 2;
            const int32_t targetTicks = static_cast<int32_t>(MAZE_ADVANCE_BEFORE_RIGHT_MM * TICKS_PER_MM + 0.5f);
            if (avgDelta >= targetTicks || (nowMs - stateEnterMs_) > 1200UL) {
                enterState(MazeRunnerState::PIVOT_RIGHT, nowMs, enc);
                return {0, 0, true};
            }
            cmd = driveStraightHeading(enc, MAZE_SLOW_PWM);
            break;
        }

        case MazeRunnerState::PIVOT_RIGHT: {
            bool done = false, timedOut = false;
            cmd = stepPivot(nowMs, enc, 90.0f, done, timedOut);
            if (done) {
                inhibitRightOpen_ = true;
                recoveryCount_    = 0;
                enterState(MazeRunnerState::ENTER_CORRIDOR, nowMs, enc);
                return {0, 0, true};
            }
            if (timedOut) {
                startRecovery(nowMs, enc, tof);
                return {0, 0, true};
            }
            break;
        }

        case MazeRunnerState::ENTER_CORRIDOR: {
            if (fBlocked) {
                enterState(MazeRunnerState::FRONT_DECISION, nowMs, enc);
                return {0, 0, true};
            }
            const int32_t avgDelta = ((enc.leftTicks - stateStartEnc_.leftTicks) +
                                      (enc.rightTicks - stateStartEnc_.rightTicks)) / 2;
            const int32_t targetTicks = static_cast<int32_t>(MAZE_ENTER_CORRIDOR_MM * TICKS_PER_MM + 0.5f);
            if (avgDelta >= targetTicks || (nowMs - stateEnterMs_) > 1500UL) {
                enterState(MazeRunnerState::FOLLOW, nowMs, enc);
                return driveStraightHeading(enc, MAZE_SLOW_PWM);
            }
            cmd = driveStraightHeading(enc, MAZE_SLOW_PWM);
            break;
        }

        case MazeRunnerState::FRONT_DECISION: {
            // Brief settle pause (40 ms) so ToF readings stabilize after braking
            if (nowMs - stateEnterMs_ < 40UL) {
                return {0, 0, true};
            }
            // Right-Hand Rule decision at front wall:
            // 1. Right open -> turn right 90
            // 2. Left open  -> turn left 90
            // 3. Dead end (Left + Front + Right blocked) -> 180 U-turn
            if (rOpen) {
                enterState(MazeRunnerState::PIVOT_RIGHT, nowMs, enc);
            } else if (!lWall) {
                enterState(MazeRunnerState::PIVOT_LEFT, nowMs, enc);
            } else {
                enterState(MazeRunnerState::PIVOT_AROUND, nowMs, enc);
            }
            return {0, 0, true};
        }

        case MazeRunnerState::PIVOT_LEFT: {
            bool done = false, timedOut = false;
            cmd = stepPivot(nowMs, enc, -90.0f, done, timedOut);
            if (done) {
                recoveryCount_ = 0;
                enterState(MazeRunnerState::FOLLOW, nowMs, enc);
                return {0, 0, true};
            }
            if (timedOut) {
                startRecovery(nowMs, enc, tof);
                return {0, 0, true};
            }
            break;
        }

        case MazeRunnerState::PIVOT_AROUND: {
            bool done = false, timedOut = false;
            cmd = stepPivot(nowMs, enc, 180.0f, done, timedOut);
            if (done) {
                inhibitRightOpen_ = true;
                recoveryCount_    = 0;
                enterState(MazeRunnerState::FOLLOW, nowMs, enc);
                return {0, 0, true};
            }
            if (timedOut) {
                startRecovery(nowMs, enc, tof);
                return {0, 0, true};
            }
            break;
        }

        case MazeRunnerState::RECOVER_BACK: {
            const int32_t avgDelta = ((enc.leftTicks - stateStartEnc_.leftTicks) +
                                      (enc.rightTicks - stateStartEnc_.rightTicks)) / 2;
            const int32_t targetBackTicks = -static_cast<int32_t>(MAZE_RECOVER_BACK_MM * TICKS_PER_MM + 0.5f);
            if (avgDelta <= targetBackTicks || (nowMs - stateEnterMs_) > 900UL) {
                enterState(MazeRunnerState::RECOVER_PIVOT, nowMs, enc);
                return {0, 0, true};
            }
            cmd = driveStraightHeading(enc, -MAZE_RECOVER_PWM);
            break;
        }

        case MazeRunnerState::RECOVER_PIVOT: {
            bool done = false, timedOut = false;
            cmd = stepPivot(nowMs, enc, recoverPivotDeg_, done, timedOut);
            if (done || timedOut) {
                enterState(MazeRunnerState::FOLLOW, nowMs, enc);
                return {0, 0, true};
            }
            break;
        }

        case MazeRunnerState::FAULT:
            return {0, 0, true};
    }

    // Check for wheel stall in active motion states (not during recovery itself)
    if (state_ != MazeRunnerState::RECOVER_BACK &&
        state_ != MazeRunnerState::RECOVER_PIVOT &&
        checkWheelStall(nowMs, enc, cmd)) {
        startRecovery(nowMs, enc, tof);
        return {0, 0, true};
    }

    return cmd;
}
