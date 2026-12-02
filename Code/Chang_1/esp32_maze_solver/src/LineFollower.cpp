#include "LineFollower.h"
#include "config.h"
#include <math.h>

namespace {
constexpr float LINE_RAD_TO_DEG_F = 57.2957795f;
constexpr float LINE_WEIGHTS[5]   = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};
} // namespace

using comp_util::clampFloat;
using comp_util::clampInt;

LineFollower::LineFollower() = default;

bool LineFollower::computeWeightedError(uint8_t mask, float& outError) {
    mask &= 0x1F;
    if (mask == 0x00 || mask == 0x1F) {
        return false;
    }

    float sum = 0.0f;
    int count = 0;
    for (uint8_t i = 0; i < 5; ++i) {
        if ((mask & (1U << i)) != 0) {
            sum += LINE_WEIGHTS[i];
            ++count;
        }
    }
    if (count == 0) return false;
    outError = sum / static_cast<float>(count);
    return true;
}

bool LineFollower::isCenteredMask(uint8_t mask) {
    mask &= 0x1F;
    // Center bit (0x04) active and neither outer bit (L2=0x01, R2=0x10) active
    return ((mask & 0x04) != 0) && ((mask & 0x11) == 0);
}

void LineFollower::reset(uint32_t nowMs, const EncoderSnapshot& enc) {
    lossHint_         = LossHint::CENTER;
    lastUpdateMs_     = nowMs;
    outerDwellMask_   = 0;
    outerDwellStartMs_ = nowMs;
    searchSign_       = 1;
    reacquireCount_   = 0;
    trackEntryEnc_    = enc;
    nonBlackSinceMs_  = nowMs;
    nonBlackTracking_ = false;
    finishArmed_      = false;
    resetPid();
    enterState(LineFollowerState::TRACKING, nowMs, enc);
}

void LineFollower::resetPid() {
    prevError_ = 0.0f;
    integral_  = 0.0f;
    filteredD_ = 0.0f;
    pidSeeded_ = false;
}

void LineFollower::enterState(LineFollowerState next, uint32_t nowMs, const EncoderSnapshot& enc) {
    state_           = next;
    stateEnterMs_    = nowMs;
    stateStartEnc_   = enc;
    reacquireCount_  = 0;
    outerDwellMask_  = 0;
    if (next == LineFollowerState::TRACKING) {
        resetPid();
    }
}

void LineFollower::updateFinishArming(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask) {
    if (finishArmed_) return;

    if (mask == LINE_MASK_ALL_BLACK) {
        nonBlackTracking_ = false;
        return;
    }

    if (!nonBlackTracking_) {
        nonBlackTracking_ = true;
        nonBlackSinceMs_  = nowMs;
    }

    const float dL = static_cast<float>(enc.leftTicks  - trackEntryEnc_.leftTicks)  / TICKS_PER_MM;
    const float dR = static_cast<float>(enc.rightTicks - trackEntryEnc_.rightTicks) / TICKS_PER_MM;
    const float travelMm = 0.5f * (dL + dR);

    if (travelMm >= FINISH_ARM_MIN_MM && (nowMs - nonBlackSinceMs_) >= FINISH_ARM_NONBLACK_MS) {
        finishArmed_ = true;
    }
}

void LineFollower::updateLossHint(uint8_t mask) {
    mask &= 0x1F;
    const bool leftOuter  = (mask & 0x01) != 0;
    const bool rightOuter = (mask & 0x10) != 0;

    if (leftOuter && !rightOuter) {
        lossHint_ = LossHint::LEFT;
    } else if (rightOuter && !leftOuter) {
        lossHint_ = LossHint::RIGHT;
    } else if (isCenteredMask(mask)) {
        // Centered sample clears any stale earlier corner cue
        lossHint_ = LossHint::CENTER;
    }
}

MotorCommand LineFollower::stepTracking(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask, float dtSec) {
    // 1. All 5 sensors black -> check finish (only if armed!)
    if (mask == LINE_MASK_ALL_BLACK) {
        if (finishArmed_) {
            enterState(LineFollowerState::FINISH_CONFIRM, nowMs, enc);
            return {static_cast<int16_t>(LINE_GAP_PWM), static_cast<int16_t>(LINE_GAP_PWM), false};
        }
        // Not armed yet (still near start pad): drive straight gently
        return {static_cast<int16_t>(LINE_GAP_PWM), static_cast<int16_t>(LINE_GAP_PWM), false};
    }

    // 2. All white -> distinguish dashed-line gap vs sharp/90-deg corner loss!
    if (mask == LINE_MASK_ALL_WHITE) {
        if (lossHint_ == LossHint::CENTER) {
            enterState(LineFollowerState::GAP_BRIDGE, nowMs, enc);
            return {static_cast<int16_t>(LINE_GAP_PWM), static_cast<int16_t>(LINE_GAP_PWM), false};
        }
        if (lossHint_ == LossHint::LEFT || lossHint_ == LossHint::RIGHT) {
            searchSign_ = (lossHint_ == LossHint::RIGHT) ? 1 : -1;
            enterState(LineFollowerState::SHARP_TURN_SEARCH, nowMs, enc);
            const int16_t l = static_cast<int16_t>(searchSign_ * LINE_TURN_SEARCH_PWM);
            const int16_t r = static_cast<int16_t>(-searchSign_ * LINE_TURN_SEARCH_PWM);
            return {l, r, false};
        }
        enterState(LineFollowerState::LOST_STOP, nowMs, enc);
        return {0, 0, true};
    }

    // 3. Partial black -> update directional hint & check outer-only dwell for tight acute/90 corners
    updateLossHint(mask);

    if (mask == 0x01 || mask == 0x10) {
        if (outerDwellMask_ != mask) {
            outerDwellMask_    = mask;
            outerDwellStartMs_ = nowMs;
        } else if ((nowMs - outerDwellStartMs_) >= LINE_OUTER_LATCH_MS) {
            searchSign_ = (mask == 0x10) ? 1 : -1;
            enterState(LineFollowerState::SHARP_TURN_SEARCH, nowMs, enc);
            const int16_t l = static_cast<int16_t>(searchSign_ * LINE_TURN_SEARCH_PWM);
            const int16_t r = static_cast<int16_t>(-searchSign_ * LINE_TURN_SEARCH_PWM);
            return {l, r, false};
        }
    } else {
        outerDwellMask_ = 0;
    }

    // 4. Weighted PID with low-pass derivative & conditional anti-windup
    float e = 0.0f;
    if (!computeWeightedError(mask, e)) {
        return {static_cast<int16_t>(LINE_MIN_PWM), static_cast<int16_t>(LINE_MIN_PWM), false};
    }

    if (!pidSeeded_) {
        prevError_ = e;
        filteredD_ = 0.0f;
        pidSeeded_ = true;
    } else {
        const float rawD = (e - prevError_) / dtSec;
        // First-order low-pass filter (tau = 0.04s)
        filteredD_ += (dtSec / (0.04f + dtSec)) * (rawD - filteredD_);
        prevError_ = e;
    }

    const float u = LINE_KP * e + LINE_KI * integral_ + LINE_KD * filteredD_;
    const float v = clampFloat(
        static_cast<float>(LINE_BASE_PWM) - 32.0f * fabsf(e) - 0.20f * fabsf(u),
        static_cast<float>(LINE_MIN_PWM),
        static_cast<float>(LINE_BASE_PWM)
    );

    const float rawL = v + u;
    const float rawR = v - u;

    // Conditional anti-windup: only integrate when neither wheel is saturated
    if (rawL >= 0.0f && rawL <= static_cast<float>(MAX_PWM) &&
        rawR >= 0.0f && rawR <= static_cast<float>(MAX_PWM)) {
        integral_ = clampFloat(integral_ + e * dtSec, -2.0f, 2.0f);
    }

    const int l = clampInt(static_cast<int>(lroundf(rawL)), -MAX_PWM, MAX_PWM);
    const int r = clampInt(static_cast<int>(lroundf(rawR)), -MAX_PWM, MAX_PWM);
    return {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
}

MotorCommand LineFollower::update(uint32_t nowMs, const EncoderSnapshot& enc, uint8_t mask) {
    mask &= 0x1F;

    const float dtSec = (nowMs > lastUpdateMs_)
        ? clampFloat(static_cast<float>(nowMs - lastUpdateMs_) * 0.001f, 0.001f, 0.1f)
        : 0.005f;
    lastUpdateMs_ = nowMs;

    if (state_ == LineFollowerState::FINISHED || state_ == LineFollowerState::LOST_STOP) {
        return {0, 0, true};
    }

    updateFinishArming(nowMs, enc, mask);

    switch (state_) {
        case LineFollowerState::TRACKING:
            return stepTracking(nowMs, enc, mask, dtSec);

        case LineFollowerState::GAP_BRIDGE: {
            if (mask == LINE_MASK_ALL_BLACK) {
                if (finishArmed_) {
                    enterState(LineFollowerState::FINISH_CONFIRM, nowMs, enc);
                    return {static_cast<int16_t>(LINE_GAP_PWM), static_cast<int16_t>(LINE_GAP_PWM), false};
                }
            } else if (mask != LINE_MASK_ALL_WHITE) {
                // Reacquired the next dash!
                enterState(LineFollowerState::TRACKING, nowMs, enc);
                return stepTracking(nowMs, enc, mask, dtSec);
            }

            const float dL = static_cast<float>(enc.leftTicks  - stateStartEnc_.leftTicks)  / TICKS_PER_MM;
            const float dR = static_cast<float>(enc.rightTicks - stateStartEnc_.rightTicks) / TICKS_PER_MM;
            const float distMm = 0.5f * (dL + dR);
            const float thetaRad = (dL - dR) / TRACK_WIDTH_MM;

            if (distMm >= LINE_GAP_MAX_MM || (nowMs - stateEnterMs_) >= LINE_GAP_MAX_MS) {
                enterState(LineFollowerState::LOST_STOP, nowMs, enc);
                return {0, 0, true};
            }

            // Straight encoder heading hold across the white gap
            const int u = clampInt(static_cast<int>(lroundf(-120.0f * thetaRad)), -30, 30);
            const int l = clampInt(LINE_GAP_PWM + u, MIN_MOVE_PWM, MAX_PWM);
            const int r = clampInt(LINE_GAP_PWM - u, MIN_MOVE_PWM, MAX_PWM);
            return {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
        }

        case LineFollowerState::SHARP_TURN_SEARCH: {
            const float dL = static_cast<float>(enc.leftTicks  - stateStartEnc_.leftTicks)  / TICKS_PER_MM;
            const float dR = static_cast<float>(enc.rightTicks - stateStartEnc_.rightTicks) / TICKS_PER_MM;
            const float rotDeg = static_cast<float>(searchSign_) * ((dL - dR) / TRACK_WIDTH_MM) * LINE_RAD_TO_DEG_F;

            if (rotDeg >= LINE_SEARCH_MIN_DEG) {
                if (isCenteredMask(mask)) {
                    ++reacquireCount_;
                    if (reacquireCount_ >= 3) {
                        enterState(LineFollowerState::TRACKING, nowMs, enc);
                        return stepTracking(nowMs, enc, mask, dtSec);
                    }
                } else {
                    reacquireCount_ = 0;
                }
            }

            if (rotDeg >= LINE_SEARCH_MAX_DEG || (nowMs - stateEnterMs_) >= LINE_SEARCH_MAX_MS) {
                enterState(LineFollowerState::LOST_STOP, nowMs, enc);
                return {0, 0, true};
            }

            const int16_t l = static_cast<int16_t>(searchSign_ * LINE_TURN_SEARCH_PWM);
            const int16_t r = static_cast<int16_t>(-searchSign_ * LINE_TURN_SEARCH_PWM);
            return {l, r, false};
        }

        case LineFollowerState::FINISH_CONFIRM: {
            if (mask != LINE_MASK_ALL_BLACK) {
                // Transient all-black glitch or corner; cancel confirmation and resume tracking
                enterState(LineFollowerState::TRACKING, nowMs, enc);
                return stepTracking(nowMs, enc, mask, dtSec);
            }

            const float dL = static_cast<float>(enc.leftTicks  - stateStartEnc_.leftTicks)  / TICKS_PER_MM;
            const float dR = static_cast<float>(enc.rightTicks - stateStartEnc_.rightTicks) / TICKS_PER_MM;
            const float distMm = 0.5f * (dL + dR);

            if ((nowMs - stateEnterMs_) >= FINISH_CONFIRM_MS &&
                distMm >= FINISH_CONFIRM_MIN_MM &&
                dL > 0.0f && dR > 0.0f) {
                enterState(LineFollowerState::FINISHED, nowMs, enc);
                return {0, 0, true};
            }

            return {static_cast<int16_t>(LINE_GAP_PWM), static_cast<int16_t>(LINE_GAP_PWM), false};
        }

        case LineFollowerState::FINISHED:
        case LineFollowerState::LOST_STOP:
            return {0, 0, true};
    }

    return {0, 0, true};
}
