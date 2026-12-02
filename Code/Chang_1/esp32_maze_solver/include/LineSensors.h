#pragma once

#include <stddef.h>
#include <stdint.h>

class LineSensors {
public:
    void begin();

    // Reads 5 digital IR sensors and packs them into bits 0..4 (L2, L1, C, R1, R2).
    // Bit = 1 means BLACK detected.
    uint8_t readMask() const;

    // Pure helper usable in native unit tests
    static uint8_t pack(bool l2, bool l1, bool c, bool r1, bool r2) {
        return static_cast<uint8_t>(
            (l2 ? 0x01 : 0) |
            (l1 ? 0x02 : 0) |
            (c  ? 0x04 : 0) |
            (r1 ? 0x08 : 0) |
            (r2 ? 0x10 : 0)
        );
    }

    static bool isAllBlack(uint8_t mask) { return (mask & 0x1F) == 0x1F; }
    static bool isAllWhite(uint8_t mask) { return (mask & 0x1F) == 0x00; }

    // Formats mask as e.g. "[.##..]" into buf (needs >= 8 bytes)
    static void formatMask(uint8_t mask, char* buf, size_t bufSize);

private:
    static bool readChannelBlack(uint8_t pin);
};
