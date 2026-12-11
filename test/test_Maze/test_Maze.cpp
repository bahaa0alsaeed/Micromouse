#include "unity.h"
#include "Maze.h"
#include "Directions.h"

#include <cstdint>

// ---------------------------------------------------------
// Directions utilities
// ---------------------------------------------------------

void test_directions_isValid_accepts_all_directions(void)
{
    TEST_ASSERT_TRUE(Directions::isValid(NORTH));
    TEST_ASSERT_TRUE(Directions::isValid(EAST));
    TEST_ASSERT_TRUE(Directions::isValid(SOUTH));
    TEST_ASSERT_TRUE(Directions::isValid(WEST));
}

void test_directions_isValid_rejects_invalid_values(void)
{
    TEST_ASSERT_FALSE(Directions::isValid(static_cast<Direction>(0)));
    TEST_ASSERT_FALSE(Directions::isValid(static_cast<Direction>(NORTH | EAST)));
    TEST_ASSERT_FALSE(Directions::isValid(static_cast<Direction>(16)));
}

void test_directions_array_contains_all_directions(void)
{
    TEST_ASSERT_EQUAL_UINT(
        4,
        sizeof(Directions::DIRECTIONS) / sizeof(Directions::DIRECTIONS[0]));

    TEST_ASSERT_EQUAL(NORTH, Directions::DIRECTIONS[0]);
    TEST_ASSERT_EQUAL(EAST, Directions::DIRECTIONS[1]);
    TEST_ASSERT_EQUAL(SOUTH, Directions::DIRECTIONS[2]);
    TEST_ASSERT_EQUAL(WEST, Directions::DIRECTIONS[3]);
}

void test_opposite_returns_expected_direction(void)
{
    TEST_ASSERT_EQUAL(SOUTH, Directions::opposite(NORTH));
    TEST_ASSERT_EQUAL(WEST, Directions::opposite(EAST));
    TEST_ASSERT_EQUAL(NORTH, Directions::opposite(SOUTH));
    TEST_ASSERT_EQUAL(EAST, Directions::opposite(WEST));
}

void test_rightOf_returns_expected_direction(void)
{
    TEST_ASSERT_EQUAL(EAST, Directions::rightOf(NORTH));
    TEST_ASSERT_EQUAL(SOUTH, Directions::rightOf(EAST));
    TEST_ASSERT_EQUAL(WEST, Directions::rightOf(SOUTH));
    TEST_ASSERT_EQUAL(NORTH, Directions::rightOf(WEST));
}

void test_leftOf_returns_expected_direction(void)
{
    TEST_ASSERT_EQUAL(WEST, Directions::leftOf(NORTH));
    TEST_ASSERT_EQUAL(NORTH, Directions::leftOf(EAST));
    TEST_ASSERT_EQUAL(EAST, Directions::leftOf(SOUTH));
    TEST_ASSERT_EQUAL(SOUTH, Directions::leftOf(WEST));
}

void test_nextPosition_moves_in_each_direction(void)
{
    TEST_ASSERT_EQUAL_INT(5, Directions::nextPosition({5, 5}, NORTH).x);
    TEST_ASSERT_EQUAL_INT(6, Directions::nextPosition({5, 5}, NORTH).y);

    TEST_ASSERT_EQUAL_INT(6, Directions::nextPosition({5, 5}, EAST).x);
    TEST_ASSERT_EQUAL_INT(5, Directions::nextPosition({5, 5}, EAST).y);

    TEST_ASSERT_EQUAL_INT(5, Directions::nextPosition({5, 5}, SOUTH).x);
    TEST_ASSERT_EQUAL_INT(4, Directions::nextPosition({5, 5}, SOUTH).y);

    TEST_ASSERT_EQUAL_INT(4, Directions::nextPosition({5, 5}, WEST).x);
    TEST_ASSERT_EQUAL_INT(5, Directions::nextPosition({5, 5}, WEST).y);
}


// ---------------------------------------------------------
// Maze dimensions and position validation
// ---------------------------------------------------------

void test_maze_dimensions_are_16_by_16(void)
{
    TEST_ASSERT_EQUAL_UINT(16, Maze::getWidth());
    TEST_ASSERT_EQUAL_UINT(16, Maze::getHeight());
}

void test_isValid_accepts_positions_inside_maze(void)
{
    TEST_ASSERT_TRUE(Maze::isValid({0, 0}));
    TEST_ASSERT_TRUE(Maze::isValid({0, 15}));
    TEST_ASSERT_TRUE(Maze::isValid({15, 0}));
    TEST_ASSERT_TRUE(Maze::isValid({15, 15}));
    TEST_ASSERT_TRUE(Maze::isValid({7, 8}));
}

void test_isValid_rejects_positions_outside_maze(void)
{
    TEST_ASSERT_FALSE(Maze::isValid({-1, 0}));
    TEST_ASSERT_FALSE(Maze::isValid({0, -1}));
    TEST_ASSERT_FALSE(Maze::isValid({16, 0}));
    TEST_ASSERT_FALSE(Maze::isValid({0, 16}));
    TEST_ASSERT_FALSE(Maze::isValid({16, 16}));
    TEST_ASSERT_FALSE(Maze::isValid({-1, -1}));
}


// ---------------------------------------------------------
// Maze initialization
// ---------------------------------------------------------

void test_new_maze_cell_is_not_visited_and_has_zero_cost(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 5}));
}

void test_new_maze_interior_directions_are_unknown(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, WEST));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, WEST));
}

void test_new_maze_outer_walls_are_present_and_known(void)
{
    Maze maze;

    for (int y = 0; y < static_cast<int>(Maze::getHeight()); y++)
    {
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({0, y}, WEST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({0, y}, WEST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({15, y}, EAST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({15, y}, EAST));
    }

    for (int x = 0; x < static_cast<int>(Maze::getWidth()); x++)
    {
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({x, 0}, SOUTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({x, 0}, SOUTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({x, 15}, NORTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({x, 15}, NORTH));
    }

    // Boundary cells still have unknown interior directions.
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({0, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({0, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({15, 5}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({15, 5}, SOUTH));
}


// ---------------------------------------------------------
// hasWall()
// ---------------------------------------------------------

void test_hasWall_returns_true_for_known_wall(void)
{
    Maze maze;

    maze.setWall({5, 5}, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 5}, NORTH));
}

void test_hasWall_returns_false_for_known_open_direction(void)
{
    Maze maze;

    maze.setOpen({5, 5}, EAST);

    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall({5, 5}, EAST));
}

void test_hasWall_keeps_other_unknown_directions_invalid(void)
{
    Maze maze;

    maze.setOpen({5, 5}, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall({5, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 5}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, WEST));
}


// ---------------------------------------------------------
// setWall()
// ---------------------------------------------------------

void test_setWall_returns_true_for_all_interior_directions(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    TEST_ASSERT_TRUE(maze.setWall(pos, NORTH));
    TEST_ASSERT_TRUE(maze.setWall(pos, EAST));
    TEST_ASSERT_TRUE(maze.setWall(pos, SOUTH));
    TEST_ASSERT_TRUE(maze.setWall(pos, WEST));
}

void test_setWall_updates_current_and_neighbor_cells(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, NORTH);
    maze.setWall(pos, EAST);
    maze.setWall(pos, SOUTH);
    maze.setWall(pos, WEST);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, WEST));

    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({6, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 4}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({4, 5}, EAST));
}

void test_setWall_marks_both_cells_known(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, WEST));
}

void test_setWall_boundary_direction_returns_false_and_preserves_wall(void)
{
    Maze maze;

    TEST_ASSERT_FALSE(maze.setWall({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 0}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 0}, NORTH));

    TEST_ASSERT_FALSE(maze.setWall({5, 15}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 15}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 15}, NORTH));

    TEST_ASSERT_FALSE(maze.setWall({0, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({0, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({0, 5}, WEST));

    TEST_ASSERT_FALSE(maze.setWall({15, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({15, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({15, 5}, EAST));
}


// ---------------------------------------------------------
// setOpen()
// ---------------------------------------------------------

void test_setOpen_returns_true_for_all_interior_directions(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    TEST_ASSERT_TRUE(maze.setOpen(pos, NORTH));
    TEST_ASSERT_TRUE(maze.setOpen(pos, EAST));
    TEST_ASSERT_TRUE(maze.setOpen(pos, SOUTH));
    TEST_ASSERT_TRUE(maze.setOpen(pos, WEST));
}

void test_setOpen_marks_directions_known_and_open_on_both_cells(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setOpen(pos, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall({5, 6}, SOUTH));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 6}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 6}, WEST));
}

void test_setOpen_clears_existing_wall_on_both_cells(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, NORTH);
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 6}, SOUTH));

    TEST_ASSERT_TRUE(maze.setOpen(pos, NORTH));

    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 6}, SOUTH));
}

void test_setOpen_from_neighbor_clears_shared_wall(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, EAST);

    TEST_ASSERT_TRUE(maze.setOpen({6, 5}, WEST));

    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall({6, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({6, 5}, WEST));
}

void test_setOpen_boundary_direction_returns_false_and_preserves_wall(void)
{
    Maze maze;

    TEST_ASSERT_FALSE(maze.setOpen({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 0}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 0}, NORTH));

    TEST_ASSERT_FALSE(maze.setOpen({5, 15}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 15}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 15}, NORTH));

    TEST_ASSERT_FALSE(maze.setOpen({0, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({0, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({0, 5}, WEST));

    TEST_ASSERT_FALSE(maze.setOpen({15, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({15, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({15, 5}, EAST));
}


// ---------------------------------------------------------
// isKnown()
// ---------------------------------------------------------

void test_isKnown_returns_false_for_unknown_interior_direction(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, WEST));
}

void test_isKnown_returns_true_for_boundary_directions(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({0, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({15, 5}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 0}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({5, 15}, NORTH));
}

void test_isKnown_is_independent_per_direction(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, WEST));
}


// ---------------------------------------------------------
// Visited state
// ---------------------------------------------------------

void test_new_cell_is_not_visited(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 5}));
}

void test_markVisited_returns_true_and_marks_cell(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    TEST_ASSERT_TRUE(maze.markVisited(pos));
    TEST_ASSERT_EQUAL(QueryResult::True, maze.isVisited(pos));
}

void test_markVisited_does_not_affect_other_cells(void)
{
    Maze maze;

    maze.markVisited({5, 5});

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isVisited({5, 5}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 6}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({6, 5}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({4, 5}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 4}));
}


// ---------------------------------------------------------
// Cost management
// ---------------------------------------------------------

void test_new_cell_has_zero_cost(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 5}));
}

void test_setCost_returns_true_and_changes_cost(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    TEST_ASSERT_TRUE(maze.setCost(pos, 42));
    TEST_ASSERT_EQUAL_UINT8(42, maze.getCost(pos));
}

void test_setCost_does_not_affect_other_cells(void)
{
    Maze maze;

    maze.setCost({5, 5}, 42);

    TEST_ASSERT_EQUAL_UINT8(42, maze.getCost({5, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 6}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({6, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({4, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 4}));
}


// ---------------------------------------------------------
// Invalid positions
// ---------------------------------------------------------

void test_invalid_position_queries_return_invalid(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({-1, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown({-1, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isVisited({-1, 5}));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({16, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown({16, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isVisited({16, 5}));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, -1}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown({5, -1}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isVisited({5, -1}));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 16}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown({5, 16}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isVisited({5, 16}));
}

void test_invalid_position_getCost_returns_uint8_max(void)
{
    Maze maze;

    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, maze.getCost({-1, 5}));
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, maze.getCost({16, 5}));
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, maze.getCost({5, -1}));
    TEST_ASSERT_EQUAL_UINT8(UINT8_MAX, maze.getCost({5, 16}));
}

void test_invalid_position_mutations_return_false(void)
{
    Maze maze;

    TEST_ASSERT_FALSE(maze.setWall({16, 5}, NORTH));
    TEST_ASSERT_FALSE(maze.setWall({-1, 5}, NORTH));
    TEST_ASSERT_FALSE(maze.setWall({5, 16}, EAST));
    TEST_ASSERT_FALSE(maze.setWall({5, -1}, EAST));

    TEST_ASSERT_FALSE(maze.setOpen({16, 5}, NORTH));
    TEST_ASSERT_FALSE(maze.setOpen({-1, 5}, NORTH));
    TEST_ASSERT_FALSE(maze.setOpen({5, 16}, EAST));
    TEST_ASSERT_FALSE(maze.setOpen({5, -1}, EAST));

    TEST_ASSERT_FALSE(maze.markVisited({16, 5}));
    TEST_ASSERT_FALSE(maze.markVisited({-1, 5}));
    TEST_ASSERT_FALSE(maze.markVisited({5, 16}));
    TEST_ASSERT_FALSE(maze.markVisited({5, -1}));

    TEST_ASSERT_FALSE(maze.setCost({16, 5}, 42));
    TEST_ASSERT_FALSE(maze.setCost({-1, 5}, 42));
    TEST_ASSERT_FALSE(maze.setCost({5, 16}, 42));
    TEST_ASSERT_FALSE(maze.setCost({5, -1}, 42));
}

void test_invalid_position_mutations_leave_state_unchanged(void)
{
    Maze maze;

    maze.setWall({16, 5}, NORTH);
    maze.setOpen({16, 5}, EAST);
    maze.markVisited({16, 5});
    maze.setCost({16, 5}, 100);

    maze.setWall({5, 16}, SOUTH);
    maze.setOpen({5, 16}, WEST);
    maze.markVisited({5, 16});
    maze.setCost({5, 16}, 100);

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({15, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({15, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({15, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({15, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({15, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({15, 5}));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 15}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 15}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 15}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 15}, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 15}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 15}));
}


// ---------------------------------------------------------
// Invalid directions
// ---------------------------------------------------------

void test_invalid_direction_queries_return_invalid(void)
{
    Maze maze;
    CellPosition pos{5, 5};
    const Direction zero = static_cast<Direction>(0);
    const Direction combined = static_cast<Direction>(NORTH | EAST);

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, zero));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown(pos, zero));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, combined));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.isKnown(pos, combined));
}

void test_invalid_direction_mutations_return_false(void)
{
    Maze maze;
    CellPosition pos{5, 5};
    const Direction zero = static_cast<Direction>(0);
    const Direction combined = static_cast<Direction>(NORTH | EAST);

    TEST_ASSERT_FALSE(maze.setWall(pos, zero));
    TEST_ASSERT_FALSE(maze.setWall(pos, combined));
    TEST_ASSERT_FALSE(maze.setOpen(pos, zero));
    TEST_ASSERT_FALSE(maze.setOpen(pos, combined));
}

void test_invalid_direction_mutations_leave_state_unchanged(void)
{
    Maze maze;
    CellPosition pos{5, 5};
    const Direction zero = static_cast<Direction>(0);
    const Direction combined = static_cast<Direction>(NORTH | EAST);

    maze.setWall(pos, zero);
    maze.setOpen(pos, combined);

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, WEST));

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, EAST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, WEST));

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({6, 5}, WEST));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({6, 5}, WEST));

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited(pos));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost(pos));
}


// ---------------------------------------------------------
// reset()
// ---------------------------------------------------------

void test_reset_clears_interior_cell_state(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    maze.setWall(pos, NORTH);
    maze.setOpen(pos, EAST);
    maze.markVisited(pos);
    maze.setCost(pos, 100);

    maze.reset();

    for (Direction dir : Directions::DIRECTIONS)
    {
        TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall(pos, dir));
        TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown(pos, dir));
    }

    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited(pos));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost(pos));
}

void test_reset_clears_neighbor_state(void)
{
    Maze maze;

    maze.setWall({5, 5}, NORTH);

    TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({5, 6}, SOUTH));

    maze.reset();

    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::Invalid, maze.hasWall({5, 6}, SOUTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 5}, NORTH));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isKnown({5, 6}, SOUTH));
}

void test_reset_restores_outer_walls(void)
{
    Maze maze;

    maze.setWall({5, 5}, NORTH);
    maze.setOpen({5, 5}, EAST);
    maze.markVisited({5, 5});
    maze.setCost({5, 5}, 100);

    maze.reset();

    for (int y = 0; y < static_cast<int>(Maze::getHeight()); y++)
    {
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({0, y}, WEST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({0, y}, WEST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({15, y}, EAST));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({15, y}, EAST));
    }

    for (int x = 0; x < static_cast<int>(Maze::getWidth()); x++)
    {
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({x, 0}, SOUTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({x, 0}, SOUTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall({x, 15}, NORTH));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown({x, 15}, NORTH));
    }
}


// ---------------------------------------------------------
// State consistency between neighboring cells
// ---------------------------------------------------------

void test_wall_is_symmetric_between_neighbors(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    for (Direction dir : Directions::DIRECTIONS)
    {
        CellPosition neighbor = Directions::nextPosition(pos, dir);
        Direction opposite = Directions::opposite(dir);

        TEST_ASSERT_TRUE(maze.setWall(pos, dir));

        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(pos, dir));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.hasWall(neighbor, opposite));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, dir));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(neighbor, opposite));
    }
}

void test_open_is_symmetric_between_neighbors(void)
{
    Maze maze;
    CellPosition pos{5, 5};

    for (Direction dir : Directions::DIRECTIONS)
    {
        CellPosition neighbor = Directions::nextPosition(pos, dir);
        Direction opposite = Directions::opposite(dir);

        TEST_ASSERT_TRUE(maze.setWall(pos, dir));
        TEST_ASSERT_TRUE(maze.setOpen(neighbor, opposite));

        TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall(pos, dir));
        TEST_ASSERT_EQUAL(QueryResult::False, maze.hasWall(neighbor, opposite));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(pos, dir));
        TEST_ASSERT_EQUAL(QueryResult::True, maze.isKnown(neighbor, opposite));
    }
}

void test_visiting_one_cell_does_not_affect_neighbors(void)
{
    Maze maze;

    maze.markVisited({5, 5});

    TEST_ASSERT_EQUAL(QueryResult::True, maze.isVisited({5, 5}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 6}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({6, 5}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({5, 4}));
    TEST_ASSERT_EQUAL(QueryResult::False, maze.isVisited({4, 5}));
}

void test_changing_cost_does_not_affect_neighbors(void)
{
    Maze maze;

    maze.setCost({5, 5}, 42);

    TEST_ASSERT_EQUAL_UINT8(42, maze.getCost({5, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 6}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({6, 5}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({5, 4}));
    TEST_ASSERT_EQUAL_UINT8(0, maze.getCost({4, 5}));
}


// ---------------------------------------------------------
// Tests
// ---------------------------------------------------------

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_directions_isValid_accepts_all_directions);
    RUN_TEST(test_directions_isValid_rejects_invalid_values);
    RUN_TEST(test_directions_array_contains_all_directions);
    RUN_TEST(test_opposite_returns_expected_direction);
    RUN_TEST(test_rightOf_returns_expected_direction);
    RUN_TEST(test_leftOf_returns_expected_direction);
    RUN_TEST(test_nextPosition_moves_in_each_direction);

    RUN_TEST(test_maze_dimensions_are_16_by_16);
    RUN_TEST(test_isValid_accepts_positions_inside_maze);
    RUN_TEST(test_isValid_rejects_positions_outside_maze);

    RUN_TEST(test_new_maze_cell_is_not_visited_and_has_zero_cost);
    RUN_TEST(test_new_maze_interior_directions_are_unknown);
    RUN_TEST(test_new_maze_outer_walls_are_present_and_known);

    RUN_TEST(test_hasWall_returns_true_for_known_wall);
    RUN_TEST(test_hasWall_returns_false_for_known_open_direction);
    RUN_TEST(test_hasWall_keeps_other_unknown_directions_invalid);

    RUN_TEST(test_setWall_returns_true_for_all_interior_directions);
    RUN_TEST(test_setWall_updates_current_and_neighbor_cells);
    RUN_TEST(test_setWall_marks_both_cells_known);
    RUN_TEST(test_setWall_boundary_direction_returns_false_and_preserves_wall);

    RUN_TEST(test_setOpen_returns_true_for_all_interior_directions);
    RUN_TEST(test_setOpen_marks_directions_known_and_open_on_both_cells);
    RUN_TEST(test_setOpen_clears_existing_wall_on_both_cells);
    RUN_TEST(test_setOpen_from_neighbor_clears_shared_wall);
    RUN_TEST(test_setOpen_boundary_direction_returns_false_and_preserves_wall);

    RUN_TEST(test_isKnown_returns_false_for_unknown_interior_direction);
    RUN_TEST(test_isKnown_returns_true_for_boundary_directions);
    RUN_TEST(test_isKnown_is_independent_per_direction);

    RUN_TEST(test_new_cell_is_not_visited);
    RUN_TEST(test_markVisited_returns_true_and_marks_cell);
    RUN_TEST(test_markVisited_does_not_affect_other_cells);

    RUN_TEST(test_new_cell_has_zero_cost);
    RUN_TEST(test_setCost_returns_true_and_changes_cost);
    RUN_TEST(test_setCost_does_not_affect_other_cells);

    RUN_TEST(test_invalid_position_queries_return_invalid);
    RUN_TEST(test_invalid_position_getCost_returns_uint8_max);
    RUN_TEST(test_invalid_position_mutations_return_false);
    RUN_TEST(test_invalid_position_mutations_leave_state_unchanged);

    RUN_TEST(test_invalid_direction_queries_return_invalid);
    RUN_TEST(test_invalid_direction_mutations_return_false);
    RUN_TEST(test_invalid_direction_mutations_leave_state_unchanged);

    RUN_TEST(test_reset_clears_interior_cell_state);
    RUN_TEST(test_reset_clears_neighbor_state);
    RUN_TEST(test_reset_restores_outer_walls);

    RUN_TEST(test_wall_is_symmetric_between_neighbors);
    RUN_TEST(test_open_is_symmetric_between_neighbors);
    RUN_TEST(test_visiting_one_cell_does_not_affect_neighbors);
    RUN_TEST(test_changing_cost_does_not_affect_neighbors);

    return UNITY_END();
}
