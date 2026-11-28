#pragma once

#include <stdint.h>

// ============================================================================
// 1. ESP32 PINOUT (Safe GPIOs - avoids UART0 1/3, Flash 6-11, strapping 12)
// ============================================================================

// I2C Bus for 3x VL53L0X Laser ToF Sensors
constexpr uint8_t PIN_I2C_SDA = 21;
constexpr uint8_t PIN_I2C_SCL = 22;
constexpr uint32_t I2C_FREQ_HZ = 400000;

// VL53L0X XSHUT (Active-LOW shutdown) pins
constexpr uint8_t PIN_XSHUT_LEFT  = 16;
constexpr uint8_t PIN_XSHUT_FRONT = 15;
constexpr uint8_t PIN_XSHUT_RIGHT = 4;

// Unique I2C addresses assigned at boot (default is 0x29)
constexpr uint8_t ADDR_TOF_LEFT  = 0x30;
constexpr uint8_t ADDR_TOF_FRONT = 0x31;
constexpr uint8_t ADDR_TOF_RIGHT = 0x32;

// TB6612FNG Dual Motor Driver
constexpr uint8_t PIN_MOTOR_STBY = 13;
constexpr uint8_t PIN_MOTOR_PWMA = 25; // Left motor PWM
constexpr uint8_t PIN_MOTOR_AIN1 = 26;
constexpr uint8_t PIN_MOTOR_AIN2 = 27;
constexpr uint8_t PIN_MOTOR_PWMB = 14; // Right motor PWM
constexpr uint8_t PIN_MOTOR_BIN1 = 32;
constexpr uint8_t PIN_MOTOR_BIN2 = 33;

// Quadrature Encoders (configured with INPUT_PULLUP; power encoder VCC at 3.3V!)
constexpr uint8_t PIN_ENC_LEFT_A  = 18;
constexpr uint8_t PIN_ENC_LEFT_B  = 19;
constexpr uint8_t PIN_ENC_RIGHT_A = 23;
constexpr uint8_t PIN_ENC_RIGHT_B = 5;

// User Interface
constexpr uint8_t PIN_START_BTN  = 0; // Onboard BOOT button (active LOW)
constexpr uint8_t PIN_STATUS_LED = 2; // Onboard blue LED

// ============================================================================
// 2. POLARITY INVERSION FLAGS (Flip in software instead of re-soldering)
// ============================================================================
constexpr bool LEFT_MOTOR_INVERT  = false;
constexpr bool RIGHT_MOTOR_INVERT = false;
constexpr bool LEFT_ENC_INVERT    = false;
constexpr bool RIGHT_ENC_INVERT   = false;

// ============================================================================
// 3. KINEMATICS: GA12-N20 6VDC 300 RPM + 44mm Rubber Wheel
// ============================================================================
constexpr float WHEEL_DIAMETER_MM      = 44.0f;
constexpr float WHEEL_CIRCUMFERENCE_MM = 3.14159265f * WHEEL_DIAMETER_MM; // ~138.23 mm
constexpr float MOTOR_GEAR_RATIO       = 50.0f; // Standard for 6V 300 RPM GA12-N20

// NOTE: GA12-N20 magnetic Hall encoders commonly ship as 7 PPR (most common)
// or 3 PPR. Verify with Serial CLI command 'e' by rotating 1 wheel rev by hand:
// 7 PPR * 4 * 50 = 1400 ticks/rev; 3 PPR * 4 * 50 = 600 ticks/rev.
constexpr float ENCODER_PPR_MOTOR  = 7.0f;
constexpr float ENCODER_CPR_WHEEL  = ENCODER_PPR_MOTOR * 4.0f * MOTOR_GEAR_RATIO; // 1400.0
constexpr float TICKS_PER_MM       = ENCODER_CPR_WHEEL / WHEEL_CIRCUMFERENCE_MM;  // ~10.128 ticks/mm

// Distance between left and right wheel contact centers (measure on your chassis!)
constexpr float TRACK_WIDTH_MM     = 100.0f;

// Empirical multiplier for 90/180 deg turns to compensate for tire scrub/slip
constexpr float TURN_SCALE_FACTOR  = 1.0f;

// ============================================================================
// 4. PWM & VOLTAGE SAFETY (Protects 6V GA12-N20 on 2S 7.4V LiPo)
// ============================================================================
constexpr uint32_t PWM_FREQ_HZ       = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8; // 0..255
constexpr uint8_t PWM_CH_LEFT        = 0; // Used on Arduino-ESP32 Core 2.x
constexpr uint8_t PWM_CH_RIGHT       = 1;

// 185/255 (~72.5%) caps 8.4V full-charge 2S LiPo effective motor voltage near ~6.1V (~5.4V at 7.4V)
constexpr int MAX_PWM       = 185;
constexpr int MIN_MOVE_PWM  = 55;
constexpr int SEARCH_PWM    = 120;
constexpr int SPEED_RUN_PWM = 175;
constexpr int TURN_PWM      = 110;

// ============================================================================
// 5. MAZE GEOMETRY & VL53L0X SENSOR THRESHOLDS
// ============================================================================
constexpr uint8_t MAZE_WIDTH  = 8;
constexpr uint8_t MAZE_HEIGHT = 8;

// Default goal region: center 2x2 cells of an 8x8 maze: (3,3)..(4,4)
constexpr uint8_t GOAL_MIN_X = 3;
constexpr uint8_t GOAL_MAX_X = 4;
constexpr uint8_t GOAL_MIN_Y = 3;
constexpr uint8_t GOAL_MAX_Y = 4;

// Standard Micromouse cell = 180 mm (change to 250.0f / 300.0f if needed)
constexpr float CELL_SIZE_MM = 180.0f;

// Wall detection thresholds (mm)
constexpr uint16_t WALL_DETECT_FRONT_MM = 135;
constexpr uint16_t WALL_DETECT_SIDE_MM  = 125;

// Ideal side wall distance when centering in a corridor:
// Formula: (CELL_SIZE_MM - ROBOT_WIDTH_MM) / 2  (e.g., (180 - 60) / 2 = 60 mm)
constexpr int16_t TARGET_SIDE_WALL_MM = 60;

// Front wall stopping / alignment thresholds (mm)
constexpr uint16_t FRONT_STOP_MM          = 62;
constexpr uint16_t FRONT_IDEAL_MM         = 65;
constexpr uint16_t TOF_MAX_VALID_MM       = 1200;
constexpr int16_t  WALL_JUMP_THRESHOLD_MM = 40;

// ============================================================================
// 6. CLOSED-LOOP PID GAINS (Starting defaults for 300 RPM N20 + 44mm wheels)
// ============================================================================
// Straight-line encoder heading hold
constexpr float KP_HEADING = 0.65f;
constexpr float KD_HEADING = 0.12f;

// Corridor wall-following steering
constexpr float KP_WALL = 0.75f;
constexpr float KD_WALL = 0.20f;

// In-place pivot turn PD + center hold
constexpr float KP_TURN        = 0.85f;
constexpr float KD_TURN        = 0.15f;
constexpr float KP_TURN_CENTER = 0.35f;

// Front-wall alignment P gain
constexpr float KP_DIST = 1.20f;

