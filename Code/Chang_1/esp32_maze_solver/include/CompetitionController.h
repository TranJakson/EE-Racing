#pragma once

#include <stdint.h>
#include "CompetitionTypes.h"
#include "RightWallMazeRunner.h"
#include "LineFollower.h"

enum class CompetitionState : uint8_t {
    IDLE = 0,
    MAZE_SOLVE,
    EXIT_PAD_CROSS,
    LINE_FOLLOW,
    FINISHED,
    FAULT
};

class CompetitionController {
public:
    CompetitionController();

    void startFullRun(uint32_t nowMs, const EncoderSnapshot& enc);
    void startLineOnly(uint32_t nowMs, const EncoderSnapshot& enc);
    void stop();

    MotorCommand update(const CompetitionInput& in);

    CompetitionState getState() const { return state_; }
    MazeRunnerState getMazeState() const { return mazeRunner_.getState(); }
    LineFollowerState getLineState() const { return lineFollower_.getState(); }

    static const char* stateName(CompetitionState s);

private:
    CompetitionState state_ = CompetitionState::IDLE;
    RightWallMazeRunner mazeRunner_;
    LineFollower        lineFollower_;

    // Maze exit black-pad debounce
    bool     exitBlackActive_ = false;
    uint32_t exitBlackSinceMs_ = 0;

    // Exit-pad crossing state
    uint32_t padEnterMs_ = 0;
    EncoderSnapshot padStartEnc_{};
    int32_t  padRefDiff_ = 0;
    bool     padDepartedBlack_ = false;
    bool     padLineCandidate_ = false;
    uint32_t padLineSinceMs_ = 0;

    MotorCommand stepExitPadCross(const CompetitionInput& in);
};
