#pragma once

#include "MotorDriver.h"
#include "Encoders.h"
#include "LaserSensors.h"

class MotionController {
public:
    MotionController(MotorDriver& motors, Encoders& encoders, LaserSensors& lasers);

    // Drive straight for `numCells` cells using trapezoidal speed profile,
    // corridor wall-following, encoder heading hold, and front-wall safety stop.
    void moveCells(int numCells, int cruisePwm);

    // Pivot in place by `angleDeg` (+ = clockwise/right, - = counter-clockwise/left).
    void turnDegrees(float angleDeg);

    void turnLeft90();
    void turnRight90();
    void turnAround180();

    // Gently square up to a front wall if one is detected within WALL_DETECT_FRONT_MM.
    void alignFrontWall();

private:
    MotorDriver& motors_;
    Encoders& encoders_;
    LaserSensors& lasers_;
};

