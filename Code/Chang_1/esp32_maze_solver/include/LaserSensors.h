#pragma once

#include <stdint.h>
#include <VL53L0X.h>

struct LaserReadings {
    uint16_t leftMm;
    uint16_t frontMm;
    uint16_t rightMm;
    bool leftValid;
    bool frontValid;
    bool rightValid;
};

class LaserSensors {
public:
    // Returns bitmask of initialized sensors: bit0=left, bit1=front, bit2=right (0x07 = all OK)
    uint8_t begin();

    void readAll(LaserReadings& out);
    void readAverage(LaserReadings& out, uint8_t samples = 3);

    bool hasWallLeft(const LaserReadings& r) const;
    bool hasWallFront(const LaserReadings& r) const;
    bool hasWallRight(const LaserReadings& r) const;

    uint8_t getInitMask() const { return initMask_; }

private:
    VL53L0X tofLeft_;
    VL53L0X tofFront_;
    VL53L0X tofRight_;
    uint8_t initMask_ = 0;

    float emaLeft_  = 0.0f;
    float emaFront_ = 0.0f;
    float emaRight_ = 0.0f;
    bool  emaInit_  = false;

    bool initSingle(VL53L0X& sensor, uint8_t xshutPin, uint8_t newAddr, const char* label);
    uint16_t readSingle(VL53L0X& sensor, bool enabled, bool& valid);
};

