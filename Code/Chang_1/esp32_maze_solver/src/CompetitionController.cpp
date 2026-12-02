#include "CompetitionController.h"
#include "config.h"

using comp_util::clampInt;

CompetitionController::CompetitionController() = default;

const char* CompetitionController::stateName(CompetitionState s) {
    switch (s) {
        case CompetitionState::IDLE:           return "IDLE";
        case CompetitionState::MAZE_SOLVE:     return "MAZE_SOLVE";
        case CompetitionState::EXIT_PAD_CROSS: return "EXIT_PAD_CROSS";
        case CompetitionState::LINE_FOLLOW:    return "LINE_FOLLOW";
        case CompetitionState::FINISHED:       return "FINISHED";
        case CompetitionState::FAULT:          return "FAULT";
    }
    return "UNKNOWN";
}

void CompetitionController::startFullRun(uint32_t nowMs, const EncoderSnapshot& enc) {
    state_            = CompetitionState::MAZE_SOLVE;
    exitBlackActive_  = false;
    exitBlackSinceMs_ = nowMs;
    padDepartedBlack_ = false;
    padLineCandidate_ = false;
    mazeRunner_.reset(nowMs, enc);
}

void CompetitionController::startLineOnly(uint32_t nowMs, const EncoderSnapshot& enc) {
    state_ = CompetitionState::LINE_FOLLOW;
    lineFollower_.reset(nowMs, enc);
}

void CompetitionController::stop() {
    state_ = CompetitionState::IDLE;
}

MotorCommand CompetitionController::stepExitPadCross(const CompetitionInput& in) {
    const uint8_t mask = in.lineMask & 0x1F;

    // Safety timeout or distance cap
    const float dL = static_cast<float>(in.enc.leftTicks  - padStartEnc_.leftTicks)  / TICKS_PER_MM;
    const float dR = static_cast<float>(in.enc.rightTicks - padStartEnc_.rightTicks) / TICKS_PER_MM;
    const float travelMm = 0.5f * (dL + dR);

    if ((in.nowMs - padEnterMs_) > EXIT_PAD_TIMEOUT_MS || travelMm > EXIT_PAD_MAX_MM) {
        state_ = CompetitionState::FAULT;
        return {0, 0, true};
    }

    // Track departure from the solid black square
    if (mask != LINE_MASK_ALL_BLACK) {
        padDepartedBlack_ = true;
    }

    // After driving at least EXIT_PAD_MIN_MM and leaving all-black, look for a stable partial line
    const bool validPartialLine = (mask != LINE_MASK_ALL_WHITE) && (mask != LINE_MASK_ALL_BLACK);
    if (padDepartedBlack_ && travelMm >= EXIT_PAD_MIN_MM && validPartialLine) {
        if (!padLineCandidate_) {
            padLineCandidate_ = true;
            padLineSinceMs_   = in.nowMs;
        } else if ((in.nowMs - padLineSinceMs_) >= EXIT_PAD_LINE_CONFIRM_MS) {
            state_ = CompetitionState::LINE_FOLLOW;
            lineFollower_.reset(in.nowMs, in.enc);
            return lineFollower_.update(in.nowMs, in.enc, mask);
        }
    } else {
        padLineCandidate_ = false;
    }

    // Straight encoder heading hold across the black square onto the line
    const int32_t errTicks = (in.enc.leftTicks - in.enc.rightTicks) - padRefDiff_;
    const int corr = clampInt(static_cast<int>(MAZE_KP_HEADING * static_cast<float>(errTicks)), -35, 35);
    const int l = clampInt(EXIT_PAD_CROSS_PWM - corr, MIN_MOVE_PWM, MAX_PWM);
    const int r = clampInt(EXIT_PAD_CROSS_PWM + corr, MIN_MOVE_PWM, MAX_PWM);
    return {static_cast<int16_t>(l), static_cast<int16_t>(r), false};
}

MotorCommand CompetitionController::update(const CompetitionInput& in) {
    const uint8_t mask = in.lineMask & 0x1F;

    switch (state_) {
        case CompetitionState::IDLE:
        case CompetitionState::FINISHED:
        case CompetitionState::FAULT:
            return {0, 0, true};

        case CompetitionState::MAZE_SOLVE: {
            // Monitor all-5-black pad at maze exit (preempts maze maneuvers cleanly!)
            if (mask == LINE_MASK_ALL_BLACK) {
                if (!exitBlackActive_) {
                    exitBlackActive_  = true;
                    exitBlackSinceMs_ = in.nowMs;
                } else if ((in.nowMs - exitBlackSinceMs_) >= EXIT_PAD_CONFIRM_MS) {
                    state_            = CompetitionState::EXIT_PAD_CROSS;
                    padEnterMs_       = in.nowMs;
                    padStartEnc_      = in.enc;
                    padRefDiff_       = in.enc.leftTicks - in.enc.rightTicks;
                    padDepartedBlack_ = false;
                    padLineCandidate_ = false;
                    return {0, 0, true}; // Brief brake on transition
                }
            } else {
                exitBlackActive_ = false;
            }

            MotorCommand cmd = mazeRunner_.update(in.nowMs, in.enc, in.tof);
            if (mazeRunner_.getState() == MazeRunnerState::FAULT) {
                state_ = CompetitionState::FAULT;
                return {0, 0, true};
            }
            return cmd;
        }

        case CompetitionState::EXIT_PAD_CROSS:
            return stepExitPadCross(in);

        case CompetitionState::LINE_FOLLOW: {
            MotorCommand cmd = lineFollower_.update(in.nowMs, in.enc, mask);
            if (lineFollower_.getState() == LineFollowerState::FINISHED) {
                state_ = CompetitionState::FINISHED;
                return {0, 0, true};
            }
            if (lineFollower_.getState() == LineFollowerState::LOST_STOP) {
                state_ = CompetitionState::FAULT;
                return {0, 0, true};
            }
            return cmd;
        }
    }

    return {0, 0, true};
}
