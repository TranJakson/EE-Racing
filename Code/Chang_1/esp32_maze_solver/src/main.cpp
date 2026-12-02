#include <Arduino.h>
#include "config.h"
#include "MotorDriver.h"
#include "Encoders.h"
#include "LaserSensors.h"
#include "LineSensors.h"
#include "MotionController.h"
#include "MazeSolver.h"
#include "CompetitionController.h"

enum RobotState : uint8_t {
    STATE_IDLE = 0,
    STATE_SEARCH_TO_GOAL,
    STATE_RETURN_TO_START,
    STATE_READY_SPEED_RUN,
    STATE_SPEED_RUN,
    STATE_COMPETITION_RUN
};

MotorDriver           motors;
Encoders              encoders;
LaserSensors          lasers;
LineSensors           lineSensors;
MotionController      motion(motors, encoders, lasers);
MazeSolver            solver;
CompetitionController competition;

RobotState       state = STATE_IDLE;
CompetitionState lastCompState = CompetitionState::IDLE;

namespace {
char g_mapBuf[2048];

void printHelp() {
    Serial.println(F("\n=== ESP32 Robocon Maze + Line-Follower CLI ==="));
    Serial.println(F("  h : Print this help menu"));
    Serial.println(F("  c : Start Competition Run (Right-Wall Maze -> Exit Pad -> Line -> Finish)"));
    Serial.println(F("  x : Start Line-Follower Only Run (Stage 2 test)"));
    Serial.println(F("  i : Stream live 5-channel IR line sensors (any key to stop)"));
    Serial.println(F("  s : Start Flood-Fill Search Run (Goal -> Return to Start)"));
    Serial.println(F("  f : Start Speed Run (using mapped maze)"));
    Serial.println(F("  r : Reset maze map & pose to (0,0) NORTH"));
    Serial.println(F("  m : Print ASCII maze map & flood distances"));
    Serial.println(F("  l : Stream live VL53L0X laser readings (any key to stop)"));
    Serial.println(F("  e : Stream live encoder ticks & mm (any key to stop)"));
    Serial.println(F("  t : Motor polarity test (Left 0.5s, Right 0.5s)"));
    Serial.println(F("  1 : Drive straight 1 cell (180 mm) & print telemetry"));
    Serial.println(F("  2 : Turn 90 deg RIGHT in place"));
    Serial.println(F("  3 : Turn 90 deg LEFT in place"));
    Serial.println(F("  4 : Turn 180 deg in place"));
    Serial.println(F("  [BOOT button GPIO0] : Start Competition Run (IDLE) / Speed Run (READY) / Stop (RUNNING)"));
}

void printMap() {
    solver.formatAsciiMap(g_mapBuf, sizeof(g_mapBuf));
    Serial.printf("\nPose: (%u, %u) Dir=%u\n", solver.getX(), solver.getY(), static_cast<unsigned>(solver.getDir()));
    Serial.print(g_mapBuf);
}

void turnToDirection(Direction targetDir) {
    const uint8_t diff = (static_cast<uint8_t>(targetDir) - static_cast<uint8_t>(solver.getDir()) + 4) & 0x03;
    if (diff == 0) return;

    // Square up against front wall before turning if one is present
    LaserReadings r{};
    lasers.readAverage(r, 2);
    if (lasers.hasWallFront(r)) {
        motion.alignFrontWall();
    }

    if (diff == 1)      motion.turnRight90();
    else if (diff == 2) motion.turnAround180();
    else if (diff == 3) motion.turnLeft90();
}

void streamLasers() {
    Serial.println(F("[CLI] Streaming VL53L0X (press any key to stop)..."));
    while (!Serial.available()) {
        LaserReadings r{};
        lasers.readAll(r);
        Serial.printf("L:%4umm(%c)  F:%4umm(%c)  R:%4umm(%c)\n",
                      r.leftMm,  lasers.hasWallLeft(r)  ? 'W' : '.',
                      r.frontMm, lasers.hasWallFront(r) ? 'W' : '.',
                      r.rightMm, lasers.hasWallRight(r) ? 'W' : '.');
        delay(100);
    }
    while (Serial.available()) Serial.read();
}

void streamLineSensors() {
    Serial.println(F("[CLI] Streaming 5-ch Line Sensors L2..R2 (press any key to stop)..."));
    char maskStr[8];
    while (!Serial.available()) {
        const uint8_t mask = lineSensors.readMask();
        LineSensors::formatMask(mask, maskStr, sizeof(maskStr));
        const char* tag = LineSensors::isAllBlack(mask) ? "ALL-BLACK"
                        : (LineSensors::isAllWhite(mask) ? "ALL-WHITE" : "LINE");
        Serial.printf("Line: %s (0x%02X) %s\n", maskStr, mask, tag);
        delay(80);
    }
    while (Serial.available()) Serial.read();
}

void startCompetitionMode(bool lineOnly) {
    EncoderSnapshot snap{};
    encoders.getSnapshot(snap.leftTicks, snap.rightTicks);
    if (lineOnly) {
        Serial.println(F("[Comp] Starting LINE-FOLLOWER ONLY run in 1s..."));
        delay(1000);
        encoders.getSnapshot(snap.leftTicks, snap.rightTicks);
        competition.startLineOnly(millis(), snap);
    } else {
        Serial.println(F("[Comp] Starting FULL COMPETITION run (Maze -> Pad -> Line -> Finish) in 1s..."));
        delay(1000);
        encoders.getSnapshot(snap.leftTicks, snap.rightTicks);
        competition.startFullRun(millis(), snap);
    }
    lastCompState = competition.getState();
    Serial.printf("[Comp] State -> %s\n", CompetitionController::stateName(lastCompState));
    state = STATE_COMPETITION_RUN;
}

bool checkBootButtonPressed();

void stepCompetitionRun() {
    // Allow instant emergency stop via Serial or BOOT button
    if (Serial.available() || checkBootButtonPressed()) {
        while (Serial.available()) Serial.read();
        motors.brake(80);
        competition.stop();
        state = STATE_IDLE;
        Serial.println(F("[Comp] Aborted by user -> IDLE"));
        return;
    }

    CompetitionInput in{};
    in.nowMs = millis();
    encoders.getSnapshot(in.enc.leftTicks, in.enc.rightTicks);
    in.lineMask = lineSensors.readMask();

    // Only poll VL53L0X over I2C while in MAZE_SOLVE so LINE_FOLLOW runs at ~200 Hz!
    if (competition.getState() == CompetitionState::MAZE_SOLVE) {
        LaserReadings r{};
        lasers.readAll(r);
        in.tof.leftMm     = r.leftMm;
        in.tof.frontMm    = r.frontMm;
        in.tof.rightMm    = r.rightMm;
        in.tof.leftValid  = r.leftValid;
        in.tof.frontValid = r.frontValid;
        in.tof.rightValid = r.rightValid;
    }

    const MotorCommand cmd = competition.update(in);
    const CompetitionState currState = competition.getState();

    if (currState != lastCompState) {
        Serial.printf("[Comp] State: %s -> %s\n",
                      CompetitionController::stateName(lastCompState),
                      CompetitionController::stateName(currState));
        lastCompState = currState;
    }

    if (currState == CompetitionState::FINISHED) {
        motors.brake(120);
        Serial.println(F("[Comp] FINISH SQUARE REACHED! Stopped cleanly."));
        state = STATE_IDLE;
        return;
    }

    if (currState == CompetitionState::FAULT) {
        motors.brake(120);
        Serial.println(F("[Comp] FAULT / LOST LINE! Stopped safely."));
        state = STATE_IDLE;
        return;
    }

    if (cmd.brake) {
        motors.brake(25);
    } else {
        motors.setMotors(cmd.leftPwm, cmd.rightPwm);
    }

    // 200 Hz in line/pad modes, ~100 Hz in maze mode
    delay(currState == CompetitionState::MAZE_SOLVE ? 10 : 5);
}

void streamEncoders() {
    encoders.reset();
    Serial.println(F("[CLI] Streaming Encoders (rotate wheel 1 rev by hand to check CPR; any key to stop)..."));
    while (!Serial.available()) {
        Serial.printf("L: %6ld ticks (%6.1f mm) | R: %6ld ticks (%6.1f mm)\n",
                      static_cast<long>(encoders.getLeftTicks()), encoders.getLeftMm(),
                      static_cast<long>(encoders.getRightTicks()), encoders.getRightMm());
        delay(100);
    }
    while (Serial.available()) Serial.read();
}

void motorPolarityTest() {
    Serial.println(F("[CLI] Testing LEFT motor forward (0.5s)..."));
    motors.setMotors(110, 0);
    delay(500);
    motors.brake(100);

    Serial.println(F("[CLI] Testing RIGHT motor forward (0.5s)..."));
    motors.setMotors(0, 110);
    delay(500);
    motors.brake(100);
    Serial.println(F("[CLI] Done. Flip LEFT_MOTOR_INVERT / RIGHT_MOTOR_INVERT in config.h if needed."));
}

bool checkBootButtonPressed() {
    static bool lastBtn = HIGH;
    static uint32_t lastDebounceMs = 0;

    bool curr = digitalRead(PIN_START_BTN);
    if (curr != lastBtn && (millis() - lastDebounceMs) > 50) {
        lastDebounceMs = millis();
        lastBtn = curr;
        if (curr == LOW) {
            return true;
        }
    }
    return false;
}

void handleCliCommand(char cmd) {
    switch (cmd) {
        case 'h': case 'H':
            printHelp();
            break;
        case 'c': case 'C':
            startCompetitionMode(false);
            break;
        case 'x': case 'X':
            startCompetitionMode(true);
            break;
        case 'i': case 'I':
            streamLineSensors();
            break;
        case 's': case 'S':
            Serial.println(F("[Run] Starting Flood-Fill Search Run in 1s..."));
            delay(1000);
            state = STATE_SEARCH_TO_GOAL;
            break;
        case 'f': case 'F':
            Serial.println(F("[Run] Starting Speed Run in 1s..."));
            delay(1000);
            state = STATE_SPEED_RUN;
            break;
        case 'r': case 'R':
            solver.reset();
            state = STATE_IDLE;
            Serial.println(F("[Maze] Reset to (0,0) NORTH."));
            break;
        case 'm': case 'M':
            printMap();
            break;
        case 'l': case 'L':
            streamLasers();
            break;
        case 'e': case 'E':
            streamEncoders();
            break;
        case 't': case 'T':
            motorPolarityTest();
            break;
        case '1':
            Serial.println(F("[Cal] Moving 1 cell..."));
            motion.moveCells(1, SEARCH_PWM);
            Serial.printf("[Cal] L=%.1f mm, R=%.1f mm\n", encoders.getLeftMm(), encoders.getRightMm());
            break;
        case '2':
            Serial.println(F("[Cal] Turning 90 deg RIGHT..."));
            motion.turnRight90();
            break;
        case '3':
            Serial.println(F("[Cal] Turning 90 deg LEFT..."));
            motion.turnLeft90();
            break;
        case '4':
            Serial.println(F("[Cal] Turning 180 deg..."));
            motion.turnAround180();
            break;
        default:
            break;
    }
}

void runFloodSearchStep(bool targetStart) {
    LaserReadings r{};
    lasers.readAverage(r, 3);
    solver.updateWallsFromSensors(
        lasers.hasWallLeft(r),
        lasers.hasWallFront(r),
        lasers.hasWallRight(r)
    );

    if ((!targetStart && solver.isAtGoal()) || (targetStart && solver.isAtStart())) {
        motors.brake(50);
        if (!targetStart) {
            Serial.println(F("[Maze] GOAL REACHED! Returning to Start..."));
            printMap();
            state = STATE_RETURN_TO_START;
        } else {
            Serial.println(F("[Maze] RETURNED TO START! Facing NORTH, ready for Speed Run."));
            turnToDirection(NORTH);
            printMap();
            state = STATE_READY_SPEED_RUN;
        }
        return;
    }

    solver.computeFloodFill(targetStart, false);
    int8_t next = solver.chooseNextDirection(false);
    if (next < 0) {
        Serial.println(F("[Maze] ERROR: No valid path! Stopping."));
        motors.brake(50);
        state = STATE_IDLE;
        return;
    }

    const Direction nextDir = static_cast<Direction>(next);
    turnToDirection(nextDir);
    motion.moveCells(1, SEARCH_PWM);
    solver.stepVirtual(nextDir);
}

void executeSpeedRun() {
    constexpr uint8_t MAX_SEGS = MAZE_WIDTH * MAZE_HEIGHT;
    Direction dirs[MAX_SEGS];
    uint8_t   counts[MAX_SEGS];

    const uint8_t segCount = solver.buildSpeedRunPath(dirs, counts, MAX_SEGS);
    if (segCount == 0) {
        Serial.println(F("[SpeedRun] ERROR: No visited path to goal! Run Search ('s') first."));
        state = STATE_IDLE;
        return;
    }

    Serial.printf("[SpeedRun] Executing %u straight segments...\n", segCount);
    for (uint8_t i = 0; i < segCount; ++i) {
        turnToDirection(dirs[i]);
        motion.moveCells(counts[i], SPEED_RUN_PWM);
        for (uint8_t c = 0; c < counts[i]; ++c) {
            solver.stepVirtual(dirs[i]);
        }
    }

    motors.brake(60);
    Serial.println(F("[SpeedRun] COMPLETE!"));
    state = STATE_READY_SPEED_RUN;
}
} // namespace

void setup() {
    Serial.begin(115200);
    delay(200);

    pinMode(PIN_START_BTN, INPUT_PULLUP);
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, LOW);

    motors.begin();
    encoders.begin();
    lineSensors.begin();

    const uint8_t tofMask = lasers.begin();
    if (tofMask != 0x07) {
        Serial.printf("[WARN] VL53L0X init mask = 0x%02X (expected 0x07). Check I2C/XSHUT wiring!\n", tofMask);
    }

    solver.reset();
    printHelp();
}

void loop() {
    if (state == STATE_IDLE || state == STATE_READY_SPEED_RUN) {
        // Blink status LED slowly when idle, fast when ready for speed run
        digitalWrite(PIN_STATUS_LED, ((millis() / (state == STATE_READY_SPEED_RUN ? 200 : 700)) % 2) == 0);

        if (Serial.available()) {
            char cmd = static_cast<char>(Serial.read());
            if (cmd != '\r' && cmd != '\n' && cmd != ' ') {
                handleCliCommand(cmd);
            }
        }

        if (checkBootButtonPressed()) {
            if (state == STATE_READY_SPEED_RUN) {
                Serial.println(F("[Button] Triggered! Starting Speed Run in 1s..."));
                delay(1000);
                state = STATE_SPEED_RUN;
            } else {
                startCompetitionMode(false);
            }
        }
        return;
    }

    digitalWrite(PIN_STATUS_LED, HIGH);

    switch (state) {
        case STATE_SEARCH_TO_GOAL:
            runFloodSearchStep(false);
            break;
        case STATE_RETURN_TO_START:
            runFloodSearchStep(true);
            break;
        case STATE_SPEED_RUN:
            executeSpeedRun();
            break;
        case STATE_COMPETITION_RUN:
            stepCompetitionRun();
            break;
        default:
            state = STATE_IDLE;
            break;
    }
}

