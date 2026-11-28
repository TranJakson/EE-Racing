#pragma once

#include <stdint.h>

class MotorDriver {
public:
    void begin();
    void enable(bool enabled);
    void setMotors(int leftPwm, int rightPwm);
    void brake(uint16_t durationMs = 40);
    void coast();

private:
    void writeChannel(uint8_t in1, uint8_t in2, uint8_t pwmPin, uint8_t pwmCh, int pwm);
};

