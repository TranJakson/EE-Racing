#pragma once

#include <stddef.h>
#include <stdint.h>
#include "config.h"

enum Direction : uint8_t {
    NORTH = 0,
    EAST  = 1,
    SOUTH = 2,
    WEST  = 3
};

constexpr uint8_t WALL_NORTH   = 0x01;
constexpr uint8_t WALL_EAST    = 0x02;
constexpr uint8_t WALL_SOUTH   = 0x04;
constexpr uint8_t WALL_WEST    = 0x08;
constexpr uint8_t CELL_VISITED = 0x10;

class MazeSolver {
public:
    MazeSolver();

    void reset();
    void setGoalRegion(uint8_t minX, uint8_t maxX, uint8_t minY, uint8_t maxY);

    bool isGoal(uint8_t x, uint8_t y) const;
    bool isAtGoal() const;
    bool isAtStart() const;
    bool isVisited(uint8_t x, uint8_t y) const;
    bool hasWall(uint8_t x, uint8_t y, Direction dir) const;

    void setWall(uint8_t x, uint8_t y, Direction dir);
    void updateWallsFromSensors(bool wallLeft, bool wallFront, bool wallRight);

    void computeFloodFill(bool targetStart, bool onlyVisited);
    int8_t chooseNextDirection(bool onlyVisited) const;
    void stepVirtual(Direction nextDir);

    // Builds run-length encoded straight segments for the Speed Run.
    // Returns number of segments written (0 if no valid path exists).
    uint8_t buildSpeedRunPath(Direction* outDirs, uint8_t* outCounts, uint8_t maxSegments);

    uint8_t getX() const { return x_; }
    uint8_t getY() const { return y_; }
    Direction getDir() const { return dir_; }
    uint16_t getFloodDist(uint8_t x, uint8_t y) const;

    void formatAsciiMap(char* buf, size_t bufSize) const;

private:
    uint8_t cells_[MAZE_HEIGHT][MAZE_WIDTH];
    uint16_t dist_[MAZE_HEIGHT][MAZE_WIDTH];

    uint8_t x_ = 0;
    uint8_t y_ = 0;
    Direction dir_ = NORTH;

    uint8_t goalMinX_ = GOAL_MIN_X;
    uint8_t goalMaxX_ = GOAL_MAX_X;
    uint8_t goalMinY_ = GOAL_MIN_Y;
    uint8_t goalMaxY_ = GOAL_MAX_Y;

    static constexpr uint16_t INF_DIST = 0xFFFF;
    static uint8_t dirToWallBit(Direction d);
    static Direction oppositeDir(Direction d);
    static bool stepCoord(uint8_t x, uint8_t y, Direction d, uint8_t& nx, uint8_t& ny);
};

