#include "MotionController.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>

MotionController::MotionController(MotorDriver& motors, Encoders& encoders, LaserSensors& lasers)
    : motors_(motors), encoders_(encoders), lasers_(lasers) {}

void MotionController::moveCells(int numCells, int cruisePwm) {
    if (numCells <= 0) return;

    const int32_t oneCellTicks = static_cast<int32_t>(CELL_SIZE_MM * TICKS_PER_MM + 0.5f);
    const int32_t targetTicks  = static_cast<int32_t>(numCells * CELL_SIZE_MM * TICKS_PER_MM + 0.5f);
    const int32_t accelTicks   = max<int32_t>(1, oneCellTicks / 4);
    const int32_t decelTicks   = max<int32_t>(1, (oneCellTicks * 35) / 100);

    encoders_.reset();

    enum SteerMode : uint8_t { MODE_ENC = 0, MODE_BOTH, MODE_LEFT, MODE_RIGHT };
    SteerMode prevMode = MODE_ENC;

    int32_t encRefDiff  = 0;
    float   prevEncErr  = 0.0f;
    float   prevWallErr = 0.0f;

    uint16_t prevLeftMm  = 0;
    uint16_t prevRightMm = 0;
    bool     hasPrevLeft  = false;
    bool     hasPrevRight = false;

    const uint32_t startMs = millis();
    const uint32_t timeoutMs = static_cast<uint32_t>(numCells) * 2500UL + 1200UL;

    while (true) {
        if (millis() - startMs > timeoutMs) {
            Serial.println("[Motion] moveCells timeout!");
            break;
        }

        const int32_t leftTicks  = encoders_.getLeftTicks();
        const int32_t rightTicks = encoders_.getRightTicks();
        const int32_t avgTicks   = (leftTicks + rightTicks) / 2;

        if (avgTicks >= targetTicks) {
            break;
        }

        LaserReadings r{};
        lasers_.readAll(r);

        // Front-wall safety cutoff on the final cell
        if ((targetTicks - avgTicks) <= oneCellTicks && r.frontValid && r.frontMm <= FRONT_STOP_MM) {
            break;
        }

        // Trapezoidal speed profile
        int basePwm = cruisePwm;
        if (avgTicks < accelTicks) {
            float ratio = static_cast<float>(avgTicks) / static_cast<float>(accelTicks);
            basePwm = MIN_MOVE_PWM + static_cast<int>((cruisePwm - MIN_MOVE_PWM) * ratio);
        } else if ((targetTicks - avgTicks) < decelTicks) {
            float ratio = static_cast<float>(targetTicks - avgTicks) / static_cast<float>(decelTicks);
            basePwm = MIN_MOVE_PWM + static_cast<int>((cruisePwm - MIN_MOVE_PWM) * ratio);
        }
        basePwm = constrain(basePwm, MIN_MOVE_PWM, MAX_PWM);

        // Check wall availability & reject sudden jumps at corridor openings
        bool useLeft  = lasers_.hasWallLeft(r);
        bool useRight = lasers_.hasWallRight(r);

        if (useLeft && hasPrevLeft && abs(static_cast<int>(r.leftMm) - static_cast<int>(prevLeftMm)) > WALL_JUMP_THRESHOLD_MM) {
            useLeft = false;
        }
        if (useRight && hasPrevRight && abs(static_cast<int>(r.rightMm) - static_cast<int>(prevRightMm)) > WALL_JUMP_THRESHOLD_MM) {
            useRight = false;
        }

        hasPrevLeft  = r.leftValid;
        hasPrevRight = r.rightValid;
        prevLeftMm   = r.leftMm;
        prevRightMm  = r.rightMm;

        SteerMode mode = MODE_ENC;
        if (useLeft && useRight) mode = MODE_BOTH;
        else if (useLeft)        mode = MODE_LEFT;
        else if (useRight)       mode = MODE_RIGHT;

        // Bumpless transfer when switching between wall-following and encoder hold
        if (mode != prevMode) {
            encRefDiff  = leftTicks - rightTicks;
            prevEncErr  = 0.0f;
            prevWallErr = 0.0f;
            prevMode    = mode;
        }

        float steer = 0.0f;
        if (mode == MODE_ENC) {
            float encErr = static_cast<float>((leftTicks - rightTicks) - encRefDiff);
            steer = KP_HEADING * encErr + KD_HEADING * (encErr - prevEncErr);
            prevEncErr = encErr;
        } else {
            float wallErr = 0.0f;
            if (mode == MODE_BOTH) {
                wallErr = static_cast<float>(r.leftMm) - static_cast<float>(r.rightMm);
            } else if (mode == MODE_LEFT) {
                wallErr = static_cast<float>(r.leftMm) - static_cast<float>(TARGET_SIDE_WALL_MM);
            } else {
                wallErr = static_cast<float>(TARGET_SIDE_WALL_MM) - static_cast<float>(r.rightMm);
            }
            // Positive wallErr means robot is too far right (leftDist > rightDist) -> steer left (slow left, speed right)
            steer = -(KP_WALL * wallErr + KD_WALL * (wallErr - prevWallErr));
            prevWallErr = wallErr;
        }

        int corr = constrain(static_cast<int>(steer), -cruisePwm / 2, cruisePwm / 2);
        motors_.setMotors(basePwm - corr, basePwm + corr);

        delay(10); // 100 Hz control loop
    }

    motors_.brake(40);
}

void MotionController::turnDegrees(float angleDeg) {
    if (fabsf(angleDeg) < 1.0f) return;

    const int dirSign = (angleDeg > 0.0f) ? 1 : -1; // +1 = CW (Right), -1 = CCW (Left)
    const float arcMm = 3.14159265f * TRACK_WIDTH_MM * (fabsf(angleDeg) / 360.0f);
    const int32_t targetRotTicks = static_cast<int32_t>(arcMm * TICKS_PER_MM * TURN_SCALE_FACTOR + 0.5f);

    encoders_.reset();

    float prevErr = static_cast<float>(targetRotTicks);
    const uint32_t startMs = millis();
    constexpr uint32_t TIMEOUT_MS = 1500;

    while (true) {
        if (millis() - startMs > TIMEOUT_MS) {
            Serial.println("[Motion] turnDegrees timeout!");
            break;
        }

        const int32_t leftTicks  = encoders_.getLeftTicks();
        const int32_t rightTicks = encoders_.getRightTicks();

        const int32_t rotTicks = (dirSign > 0)
            ? (leftTicks - rightTicks) / 2
            : (rightTicks - leftTicks) / 2;

        const float err = static_cast<float>(targetRotTicks - rotTicks);
        if (err <= 4.0f) {
            break;
        }

        float pOut = KP_TURN * err + KD_TURN * (err - prevErr);
        prevErr = err;

        int turnPwm = constrain(static_cast<int>(pOut), MIN_MOVE_PWM, TURN_PWM);

        // Center-hold keeps pivot centered if one tire slips more than the other
        const float sumTicks = static_cast<float>(leftTicks + rightTicks);
        const int centerCorr = constrain(static_cast<int>(sumTicks * KP_TURN_CENTER), -30, 30);

        const int leftCmd  = dirSign * turnPwm - centerCorr;
        const int rightCmd = -dirSign * turnPwm - centerCorr;

        motors_.setMotors(leftCmd, rightCmd);
        delay(10);
    }

    motors_.brake(50);
}

void MotionController::turnLeft90() {
    turnDegrees(-90.0f);
}

void MotionController::turnRight90() {
    turnDegrees(90.0f);
}

void MotionController::turnAround180() {
    turnDegrees(180.0f);
}

void MotionController::alignFrontWall() {
    LaserReadings r{};
    lasers_.readAverage(r, 3);
    if (!r.frontValid || r.frontMm > WALL_DETECT_FRONT_MM) {
        return;
    }

    const uint32_t startMs = millis();
    while (millis() - startMs < 350) {
        lasers_.readAll(r);
        if (!r.frontValid) break;

        int err = static_cast<int>(r.frontMm) - static_cast<int>(FRONT_IDEAL_MM);
        if (abs(err) <= 3) break;

        int pwm = static_cast<int>(err * KP_DIST);
        if (pwm > 0) pwm = constrain(pwm, MIN_MOVE_PWM, 95);
        else         pwm = constrain(pwm, -95, -MIN_MOVE_PWM);

        motors_.setMotors(pwm, pwm);
        delay(15);
    }

    motors_.brake(35);
}

