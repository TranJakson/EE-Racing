#pragma once

#include <stdint.h>

// Hardware-independent shared structs for Competition Mode
// (Safe to include in both ESP32 firmware and native unit tests)

struct EncoderSnapshot {
    int32_t leftTicks  = 0;
    int32_t rightTicks = 0;
};

struct ToFReadings {
    uint16_t leftMm     = 1200;
    uint16_t frontMm    = 1200;
    uint16_t rightMm    = 1200;
    bool     leftValid  = false;
    bool     frontValid = false;
    bool     rightValid = false;
};

struct MotorCommand {
    int16_t leftPwm  = 0;
    int16_t rightPwm = 0;
    bool    brake    = false;
};

struct CompetitionInput {
    uint32_t        nowMs    = 0;
    EncoderSnapshot enc      = {};
    ToFReadings     tof      = {};
    uint8_t         lineMask = 0; // Bits 0..4 (L2..R2), 1 = black
};

namespace comp_util {
inline int clampInt(int v, int lo, int hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

inline float clampFloat(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}
} // namespace comp_util
