#include <unity.h>
#include "MazeSolver.h"
#include "MazeSolver.cpp"

void setUp() {}
void tearDown() {}

void test_initial_outer_walls() {
    MazeSolver solver;
    TEST_ASSERT_EQUAL_UINT8(0, solver.getX());
    TEST_ASSERT_EQUAL_UINT8(0, solver.getY());
    TEST_ASSERT_EQUAL_UINT8(NORTH, solver.getDir());

    TEST_ASSERT_TRUE(solver.hasWall(0, 0, SOUTH));
    TEST_ASSERT_TRUE(solver.hasWall(0, 0, WEST));
    TEST_ASSERT_FALSE(solver.hasWall(0, 0, NORTH));
    TEST_ASSERT_FALSE(solver.hasWall(0, 0, EAST));
}

void test_wall_symmetry_and_sensor_mapping() {
    MazeSolver solver;
    // At (0,0) facing NORTH: left=WEST, front=NORTH, right=EAST
    solver.updateWallsFromSensors(true, false, true);
    TEST_ASSERT_TRUE(solver.hasWall(0, 0, WEST));
    TEST_ASSERT_FALSE(solver.hasWall(0, 0, NORTH));
    TEST_ASSERT_TRUE(solver.hasWall(0, 0, EAST));
    // Neighbor (1,0) must also see WEST wall
    TEST_ASSERT_TRUE(solver.hasWall(1, 0, WEST));
    TEST_ASSERT_TRUE(solver.isVisited(0, 0));
}

void test_flood_fill_avoids_dead_end_and_finds_shortest_speed_run() {
    MazeSolver solver;
    solver.setGoalRegion(2, 2, 2, 2);

    // Build a 3x3 sub-problem inside 8x8:
    // (0,0) -> (0,1) -> (0,2) is a dead end (wall EAST at (0,2), wall NORTH at (0,2))
    // Shortest open path: (0,0) -> (1,0) -> (2,0) -> (2,1) -> (2,2)
    solver.setWall(0, 0, NORTH);
    solver.setWall(0, 2, NORTH);
    solver.setWall(0, 2, EAST);
    solver.setWall(1, 0, NORTH);
    solver.setWall(1, 1, EAST);

    // Mark visited cells along the open path
    const uint8_t pathX[] = {0, 1, 2, 2, 2};
    const uint8_t pathY[] = {0, 0, 0, 1, 2};
    for (int i = 0; i < 5; ++i) {
        // Step virtually and mark visited
        while (solver.getX() != pathX[i] || solver.getY() != pathY[i]) {
            if (solver.getX() < pathX[i]) solver.stepVirtual(EAST);
            else if (solver.getY() < pathY[i]) solver.stepVirtual(NORTH);
        }
        solver.updateWallsFromSensors(false, false, false);
    }

    Direction dirs[16];
    uint8_t counts[16];
    uint8_t segs = solver.buildSpeedRunPath(dirs, counts, 16);

    TEST_ASSERT_EQUAL_UINT8(2, segs);
    TEST_ASSERT_EQUAL_UINT8(EAST, dirs[0]);
    TEST_ASSERT_EQUAL_UINT8(2, counts[0]);
    TEST_ASSERT_EQUAL_UINT8(NORTH, dirs[1]);
    TEST_ASSERT_EQUAL_UINT8(2, counts[1]);
}

int main(int argc, char** argv) {
    (void)argc;
    (void)argv;
    UNITY_BEGIN();
    RUN_TEST(test_initial_outer_walls);
    RUN_TEST(test_wall_symmetry_and_sensor_mapping);
    RUN_TEST(test_flood_fill_avoids_dead_end_and_finds_shortest_speed_run);
    return UNITY_END();
}

