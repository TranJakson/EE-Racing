#pragma once

#include <stdint.h>

class Encoders {
public:
    void begin();
    void reset();

    int32_t getLeftTicks() const;
    int32_t getRightTicks() const;
    int32_t getAverageTicks() const;
    int32_t getDiffTicks() const;
    void getSnapshot(int32_t& leftTicks, int32_t& rightTicks) const;

    float getLeftMm() const;
    float getRightMm() const;
    float getAverageMm() const;
};

