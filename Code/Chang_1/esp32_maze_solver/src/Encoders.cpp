#include "Encoders.h"
#include "config.h"
#include <Arduino.h>
#include <driver/gpio.h>

namespace {
// 4x Quadrature state lookup table indexed by (prevAB << 2) | currAB
constexpr int8_t QEM_TABLE[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

portMUX_TYPE g_encMux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t g_leftTicks  = 0;
volatile int32_t g_rightTicks = 0;
volatile uint8_t g_leftState  = 0;
volatile uint8_t g_rightState = 0;

inline uint8_t readLeftAB() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_LEFT_A))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_LEFT_B)));
}

inline uint8_t readRightAB() {
    return (static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_RIGHT_A))) << 1) |
            static_cast<uint8_t>(gpio_get_level(static_cast<gpio_num_t>(PIN_ENC_RIGHT_B)));
}

void IRAM_ATTR isrLeft() {
    uint8_t curr = readLeftAB();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_leftState & 0x03) << 2) | curr;
    g_leftTicks += LEFT_ENC_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_leftState = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}

void IRAM_ATTR isrRight() {
    uint8_t curr = readRightAB();
    portENTER_CRITICAL_ISR(&g_encMux);
    uint8_t idx = ((g_rightState & 0x03) << 2) | curr;
    g_rightTicks += RIGHT_ENC_INVERT ? -QEM_TABLE[idx] : QEM_TABLE[idx];
    g_rightState = curr;
    portEXIT_CRITICAL_ISR(&g_encMux);
}
} // namespace

void Encoders::begin() {
    pinMode(PIN_ENC_LEFT_A, INPUT_PULLUP);
    pinMode(PIN_ENC_LEFT_B, INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_A, INPUT_PULLUP);
    pinMode(PIN_ENC_RIGHT_B, INPUT_PULLUP);

    g_leftState  = readLeftAB();
    g_rightState = readRightAB();

    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_A), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT_B), isrLeft, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_A), isrRight, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT_B), isrRight, CHANGE);
}

void Encoders::reset() {
    portENTER_CRITICAL(&g_encMux);
    g_leftTicks  = 0;
    g_rightTicks = 0;
    portEXIT_CRITICAL(&g_encMux);
}

int32_t Encoders::getLeftTicks() const {
    portENTER_CRITICAL(&g_encMux);
    int32_t val = g_leftTicks;
    portEXIT_CRITICAL(&g_encMux);
    return val;
}

int32_t Encoders::getRightTicks() const {
    portENTER_CRITICAL(&g_encMux);
    int32_t val = g_rightTicks;
    portEXIT_CRITICAL(&g_encMux);
    return val;
}

int32_t Encoders::getAverageTicks() const {
    portENTER_CRITICAL(&g_encMux);
    int32_t avg = (g_leftTicks + g_rightTicks) / 2;
    portEXIT_CRITICAL(&g_encMux);
    return avg;
}

int32_t Encoders::getDiffTicks() const {
    portENTER_CRITICAL(&g_encMux);
    int32_t diff = g_leftTicks - g_rightTicks;
    portEXIT_CRITICAL(&g_encMux);
    return diff;
}

void Encoders::getSnapshot(int32_t& leftTicks, int32_t& rightTicks) const {
    portENTER_CRITICAL(&g_encMux);
    leftTicks  = g_leftTicks;
    rightTicks = g_rightTicks;
    portEXIT_CRITICAL(&g_encMux);
}

float Encoders::getLeftMm() const {
    return static_cast<float>(getLeftTicks()) / TICKS_PER_MM;
}

float Encoders::getRightMm() const {
    return static_cast<float>(getRightTicks()) / TICKS_PER_MM;
}

float Encoders::getAverageMm() const {
    return static_cast<float>(getAverageTicks()) / TICKS_PER_MM;
}

