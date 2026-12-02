#include "LineSensors.h"
#include "config.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

void LineSensors::begin() {
#ifdef ARDUINO
    // GPIOs 34, 35, 36, 39 are input-only on ESP32 (no internal pull-up/down)
    pinMode(PIN_LINE_L2, INPUT);
    pinMode(PIN_LINE_L1, INPUT);
    pinMode(PIN_LINE_C,  INPUT);
    pinMode(PIN_LINE_R1, INPUT);
    pinMode(PIN_LINE_R2, INPUT);
#endif
}

bool LineSensors::readChannelBlack(uint8_t pin) {
#ifdef ARDUINO
    const bool level = (digitalRead(pin) == HIGH);
    return LINE_SENSOR_ACTIVE_HIGH ? level : !level;
#else
    (void)pin;
    return false;
#endif
}

uint8_t LineSensors::readMask() const {
    return pack(
        readChannelBlack(PIN_LINE_L2),
        readChannelBlack(PIN_LINE_L1),
        readChannelBlack(PIN_LINE_C),
        readChannelBlack(PIN_LINE_R1),
        readChannelBlack(PIN_LINE_R2)
    );
}

void LineSensors::formatMask(uint8_t mask, char* buf, size_t bufSize) {
    if (!buf || bufSize < 8) return;
    buf[0] = '[';
    for (uint8_t i = 0; i < 5; ++i) {
        buf[1 + i] = ((mask & (1U << i)) != 0) ? '#' : '.';
    }
    buf[6] = ']';
    buf[7] = '\0';
}
