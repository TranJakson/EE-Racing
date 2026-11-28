#include "MazeSolver.h"
#include <stdio.h>
#include <string.h>

MazeSolver::MazeSolver() {
    reset();
}

void MazeSolver::reset() {
    memset(cells_, 0, sizeof(cells_));
    for (uint8_t y = 0; y < MAZE_HEIGHT; ++y) {
        for (uint8_t x = 0; x < MAZE_WIDTH; ++x) {
            dist_[y][x] = INF_DIST;
        }
    }

    // Set outer perimeter walls
    for (uint8_t x = 0; x < MAZE_WIDTH; ++x) {
        cells_[0][x] |= WALL_SOUTH;
        cells_[MAZE_HEIGHT - 1][x] |= WALL_NORTH;
    }
    for (uint8_t y = 0; y < MAZE_HEIGHT; ++y) {
        cells_[y][0] |= WALL_WEST;
        cells_[y][MAZE_WIDTH - 1] |= WALL_EAST;
    }

    x_ = 0;
    y_ = 0;
    dir_ = NORTH;
}

void MazeSolver::setGoalRegion(uint8_t minX, uint8_t maxX, uint8_t minY, uint8_t maxY) {
    goalMinX_ = minX;
    goalMaxX_ = maxX;
    goalMinY_ = minY;
    goalMaxY_ = maxY;
}

bool MazeSolver::isGoal(uint8_t x, uint8_t y) const {
    return x >= goalMinX_ && x <= goalMaxX_ && y >= goalMinY_ && y <= goalMaxY_;
}

bool MazeSolver::isAtGoal() const {
    return isGoal(x_, y_);
}

bool MazeSolver::isAtStart() const {
    return x_ == 0 && y_ == 0;
}

bool MazeSolver::isVisited(uint8_t x, uint8_t y) const {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return false;
    return (cells_[y][x] & CELL_VISITED) != 0;
}

uint8_t MazeSolver::dirToWallBit(Direction d) {
    switch (d) {
        case NORTH: return WALL_NORTH;
        case EAST:  return WALL_EAST;
        case SOUTH: return WALL_SOUTH;
        case WEST:  return WALL_WEST;
    }
    return WALL_NORTH;
}

Direction MazeSolver::oppositeDir(Direction d) {
    return static_cast<Direction>((static_cast<uint8_t>(d) + 2) & 0x03);
}

bool MazeSolver::stepCoord(uint8_t x, uint8_t y, Direction d, uint8_t& nx, uint8_t& ny) {
    switch (d) {
        case NORTH:
            if (y + 1 >= MAZE_HEIGHT) return false;
            nx = x; ny = y + 1; return true;
        case EAST:
            if (x + 1 >= MAZE_WIDTH) return false;
            nx = x + 1; ny = y; return true;
        case SOUTH:
            if (y == 0) return false;
            nx = x; ny = y - 1; return true;
        case WEST:
            if (x == 0) return false;
            nx = x - 1; ny = y; return true;
    }
    return false;
}

bool MazeSolver::hasWall(uint8_t x, uint8_t y, Direction dir) const {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return true;
    return (cells_[y][x] & dirToWallBit(dir)) != 0;
}

void MazeSolver::setWall(uint8_t x, uint8_t y, Direction dir) {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return;
    cells_[y][x] |= dirToWallBit(dir);

    uint8_t nx = 0, ny = 0;
    if (stepCoord(x, y, dir, nx, ny)) {
        cells_[ny][nx] |= dirToWallBit(oppositeDir(dir));
    }
}

void MazeSolver::updateWallsFromSensors(bool wallLeft, bool wallFront, bool wallRight) {
    cells_[y_][x_] |= CELL_VISITED;

    const Direction leftDir  = static_cast<Direction>((static_cast<uint8_t>(dir_) + 3) & 0x03);
    const Direction rightDir = static_cast<Direction>((static_cast<uint8_t>(dir_) + 1) & 0x03);

    if (wallLeft)  setWall(x_, y_, leftDir);
    if (wallFront) setWall(x_, y_, dir_);
    if (wallRight) setWall(x_, y_, rightDir);
}

void MazeSolver::computeFloodFill(bool targetStart, bool onlyVisited) {
    for (uint8_t y = 0; y < MAZE_HEIGHT; ++y) {
        for (uint8_t x = 0; x < MAZE_WIDTH; ++x) {
            dist_[y][x] = INF_DIST;
        }
    }

    // Static circular queue (no heap allocation)
    constexpr uint16_t QUEUE_CAP = MAZE_WIDTH * MAZE_HEIGHT;
    uint16_t queue[QUEUE_CAP];
    uint16_t head = 0;
    uint16_t tail = 0;

    if (targetStart) {
        dist_[0][0] = 0;
        queue[tail++] = 0;
    } else {
        for (uint8_t y = goalMinY_; y <= goalMaxY_ && y < MAZE_HEIGHT; ++y) {
            for (uint8_t x = goalMinX_; x <= goalMaxX_ && x < MAZE_WIDTH; ++x) {
                if (onlyVisited && !isVisited(x, y)) continue;
                dist_[y][x] = 0;
                queue[tail++] = static_cast<uint16_t>((y << 8) | x);
            }
        }
    }

    while (head < tail) {
        const uint16_t packed = queue[head++];
        const uint8_t cx = static_cast<uint8_t>(packed & 0xFF);
        const uint8_t cy = static_cast<uint8_t>(packed >> 8);
        const uint16_t nextDist = dist_[cy][cx] + 1;

        for (uint8_t d = 0; d < 4; ++d) {
            const Direction dir = static_cast<Direction>(d);
            if (hasWall(cx, cy, dir)) continue;

            uint8_t nx = 0, ny = 0;
            if (!stepCoord(cx, cy, dir, nx, ny)) continue;
            if (onlyVisited && !isVisited(nx, ny)) continue;

            if (dist_[ny][nx] == INF_DIST) {
                dist_[ny][nx] = nextDist;
                queue[tail++] = static_cast<uint16_t>((ny << 8) | nx);
            }
        }
    }
}

int8_t MazeSolver::chooseNextDirection(bool onlyVisited) const {
    // Tie-break preference: straight -> right -> left -> back
    const Direction candidates[4] = {
        dir_,
        static_cast<Direction>((static_cast<uint8_t>(dir_) + 1) & 0x03),
        static_cast<Direction>((static_cast<uint8_t>(dir_) + 3) & 0x03),
        static_cast<Direction>((static_cast<uint8_t>(dir_) + 2) & 0x03)
    };

    uint16_t bestDist = INF_DIST;
    int8_t bestDir = -1;

    for (uint8_t i = 0; i < 4; ++i) {
        const Direction d = candidates[i];
        if (hasWall(x_, y_, d)) continue;

        uint8_t nx = 0, ny = 0;
        if (!stepCoord(x_, y_, d, nx, ny)) continue;
        if (onlyVisited && !isVisited(nx, ny)) continue;

        if (dist_[ny][nx] < bestDist) {
            bestDist = dist_[ny][nx];
            bestDir  = static_cast<int8_t>(d);
        }
    }

    return bestDir;
}

void MazeSolver::stepVirtual(Direction nextDir) {
    uint8_t nx = 0, ny = 0;
    if (stepCoord(x_, y_, nextDir, nx, ny)) {
        x_ = nx;
        y_ = ny;
        dir_ = nextDir;
    }
}

uint8_t MazeSolver::buildSpeedRunPath(Direction* outDirs, uint8_t* outCounts, uint8_t maxSegments) {
    if (!outDirs || !outCounts || maxSegments == 0) return 0;

    computeFloodFill(false, true);

    const uint8_t savedX = x_;
    const uint8_t savedY = y_;
    const Direction savedDir = dir_;

    x_ = 0;
    y_ = 0;
    dir_ = NORTH;

    uint8_t segCount = 0;
    uint16_t guard = 0;
    constexpr uint16_t MAX_STEPS = MAZE_WIDTH * MAZE_HEIGHT * 2;

    while (!isAtGoal() && guard++ < MAX_STEPS) {
        int8_t next = chooseNextDirection(true);
        if (next < 0) {
            segCount = 0;
            break;
        }

        const Direction nd = static_cast<Direction>(next);
        if (segCount > 0 && outDirs[segCount - 1] == nd) {
            outCounts[segCount - 1]++;
        } else {
            if (segCount >= maxSegments) {
                segCount = 0;
                break;
            }
            outDirs[segCount] = nd;
            outCounts[segCount] = 1;
            segCount++;
        }

        stepVirtual(nd);
    }

    x_ = savedX;
    y_ = savedY;
    dir_ = savedDir;
    return segCount;
}

uint16_t MazeSolver::getFloodDist(uint8_t x, uint8_t y) const {
    if (x >= MAZE_WIDTH || y >= MAZE_HEIGHT) return INF_DIST;
    return dist_[y][x];
}

void MazeSolver::formatAsciiMap(char* buf, size_t bufSize) const {
    if (!buf || bufSize == 0) return;

    size_t pos = 0;
    auto append = [&](const char* s) {
        while (*s && pos + 1 < bufSize) {
            buf[pos++] = *s++;
        }
    };

    for (int y = MAZE_HEIGHT - 1; y >= 0; --y) {
        // Top walls of row y
        for (int x = 0; x < MAZE_WIDTH; ++x) {
            append("+");
            append(hasWall(x, y, NORTH) ? "---" : "   ");
        }
        append("+\n");

        // Cell contents + west/east walls
        for (int x = 0; x < MAZE_WIDTH; ++x) {
            append(hasWall(x, y, WEST) ? "|" : " ");
            if (x == x_ && y == y_) {
                const char* arrow = "^";
                if (dir_ == EAST) arrow = ">";
                else if (dir_ == SOUTH) arrow = "v";
                else if (dir_ == WEST) arrow = "<";
                char cell[5];
                snprintf(cell, sizeof(cell), " %s ", arrow);
                append(cell);
            } else if (dist_[y][x] == INF_DIST) {
                append(" . ");
            } else {
                char cell[5];
                snprintf(cell, sizeof(cell), "%3u", static_cast<unsigned>(dist_[y][x] % 1000));
                append(cell);
            }
        }
        append(hasWall(MAZE_WIDTH - 1, y, EAST) ? "|\n" : " \n");
    }

    // Bottom wall of row 0
    for (int x = 0; x < MAZE_WIDTH; ++x) {
        append("+");
        append(hasWall(x, 0, SOUTH) ? "---" : "   ");
    }
    append("+\n");
    buf[pos] = '\0';
}

