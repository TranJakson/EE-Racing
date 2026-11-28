#include "LaserSensors.h"
#include "config.h"
#include <Arduino.h>
#include <Wire.h>

uint8_t LaserSensors::begin() {
    pinMode(PIN_XSHUT_LEFT, OUTPUT);
    pinMode(PIN_XSHUT_FRONT, OUTPUT);
    pinMode(PIN_XSHUT_RIGHT, OUTPUT);

    // Put all 3 VL53L0X sensors into hardware shutdown first to avoid 0x29 collision
    digitalWrite(PIN_XSHUT_LEFT, LOW);
    digitalWrite(PIN_XSHUT_FRONT, LOW);
    digitalWrite(PIN_XSHUT_RIGHT, LOW);
    delay(15);

    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
    Wire.setClock(I2C_FREQ_HZ);

    initMask_ = 0;
    if (initSingle(tofLeft_,  PIN_XSHUT_LEFT,  ADDR_TOF_LEFT,  "LEFT"))  initMask_ |= 0x01;
    if (initSingle(tofFront_, PIN_XSHUT_FRONT, ADDR_TOF_FRONT, "FRONT")) initMask_ |= 0x02;
    if (initSingle(tofRight_, PIN_XSHUT_RIGHT, ADDR_TOF_RIGHT, "RIGHT")) initMask_ |= 0x04;

    emaInit_ = false;
    return initMask_;
}

bool LaserSensors::initSingle(VL53L0X& sensor, uint8_t xshutPin, uint8_t newAddr, const char* label) {
    digitalWrite(xshutPin, HIGH);
    delay(15);

    sensor.setTimeout(50);
    if (!sensor.init()) {
        Serial.printf("[ToF] ERROR: %s VL53L0X failed to init (XSHUT GPIO %u)\n", label, xshutPin);
        return false;
    }

    sensor.setAddress(newAddr);
    sensor.setMeasurementTimingBudget(20000); // 20 ms fast mode (~50 Hz)
    sensor.startContinuous();
    Serial.printf("[ToF] OK: %s VL53L0X -> 0x%02X\n", label, newAddr);
    return true;
}

uint16_t LaserSensors::readSingle(VL53L0X& sensor, bool enabled, bool& valid) {
    if (!enabled) {
        valid = false;
        return TOF_MAX_VALID_MM;
    }

    uint16_t mm = sensor.readRangeContinuousMillimeters();
    if (sensor.timeoutOccurred() || mm == 0 || mm > TOF_MAX_VALID_MM) {
        valid = false;
        return TOF_MAX_VALID_MM;
    }

    valid = true;
    return mm;
}

void LaserSensors::readAll(LaserReadings& out) {
    uint16_t rawL = readSingle(tofLeft_,  (initMask_ & 0x01) != 0, out.leftValid);
    uint16_t rawF = readSingle(tofFront_, (initMask_ & 0x02) != 0, out.frontValid);
    uint16_t rawR = readSingle(tofRight_, (initMask_ & 0x04) != 0, out.rightValid);

    constexpr float ALPHA = 0.55f;
    if (!emaInit_) {
        emaLeft_  = static_cast<float>(rawL);
        emaFront_ = static_cast<float>(rawF);
        emaRight_ = static_cast<float>(rawR);
        emaInit_  = true;
    } else {
        if (out.leftValid)  emaLeft_  = ALPHA * rawL + (1.0f - ALPHA) * emaLeft_;
        if (out.frontValid) emaFront_ = ALPHA * rawF + (1.0f - ALPHA) * emaFront_;
        if (out.rightValid) emaRight_ = ALPHA * rawR + (1.0f - ALPHA) * emaRight_;
    }

    out.leftMm  = out.leftValid  ? static_cast<uint16_t>(emaLeft_ + 0.5f)  : TOF_MAX_VALID_MM;
    out.frontMm = out.frontValid ? static_cast<uint16_t>(emaFront_ + 0.5f) : TOF_MAX_VALID_MM;
    out.rightMm = out.rightValid ? static_cast<uint16_t>(emaRight_ + 0.5f) : TOF_MAX_VALID_MM;
}

void LaserSensors::readAverage(LaserReadings& out, uint8_t samples) {
    if (samples == 0) samples = 1;

    uint32_t sumL = 0, sumF = 0, sumR = 0;
    uint8_t cntL = 0, cntF = 0, cntR = 0;

    for (uint8_t i = 0; i < samples; ++i) {
        LaserReadings r{};
        readAll(r);
        if (r.leftValid)  { sumL += r.leftMm;  ++cntL; }
        if (r.frontValid) { sumF += r.frontMm; ++cntF; }
        if (r.rightValid) { sumR += r.rightMm; ++cntR; }
        if (i + 1 < samples) delay(15);
    }

    out.leftValid  = (cntL > 0);
    out.frontValid = (cntF > 0);
    out.rightValid = (cntR > 0);
    out.leftMm     = out.leftValid  ? static_cast<uint16_t>(sumL / cntL) : TOF_MAX_VALID_MM;
    out.frontMm    = out.frontValid ? static_cast<uint16_t>(sumF / cntF) : TOF_MAX_VALID_MM;
    out.rightMm    = out.rightValid ? static_cast<uint16_t>(sumR / cntR) : TOF_MAX_VALID_MM;
}

bool LaserSensors::hasWallLeft(const LaserReadings& r) const {
    return r.leftValid && r.leftMm <= WALL_DETECT_SIDE_MM;
}

bool LaserSensors::hasWallFront(const LaserReadings& r) const {
    return r.frontValid && r.frontMm <= WALL_DETECT_FRONT_MM;
}

bool LaserSensors::hasWallRight(const LaserReadings& r) const {
    return r.rightValid && r.rightMm <= WALL_DETECT_SIDE_MM;
}

