#pragma once
#include <cstdint>
#include "Directions.h"

// Represents the outcome of a query that can fail due to invalid input.
enum class QueryResult : uint8_t
{
    Invalid,    // The query cannot be completed due to invalid input or unknown state.
    False,      // The input is valid, but the queried condition is false.
    True        // The input is valid, and the queried condition is true.
};

struct Cell
{
    // Bitmask of walls that physically exist in this cell.
    uint8_t walls = 0;

    // Bitmask of directions whose state is already known (wall or open).
    uint8_t known = 0;

    bool visited = false;

    uint8_t cost = 0;
};

class Maze
{

public:
    Maze();

    static unsigned int getWidth() { return WIDTH; };

    static unsigned int getHeight() { return HEIGHT; };

    static bool isValid(const CellPosition& pos);

    [[nodiscard]] QueryResult hasWall(const CellPosition& pos, Direction dir) const;

    bool setWall(const CellPosition& pos, Direction dir);

    [[nodiscard]] QueryResult isKnown(const CellPosition& pos, Direction dir) const;

    bool setOpen(const CellPosition& pos, Direction dir);

    [[nodiscard]] QueryResult isVisited(const CellPosition& pos) const;

    bool markVisited(const CellPosition& pos);

    // Returns UINT8_MAX if the supplied position is invalid.
    [[nodiscard]] uint8_t getCost(const CellPosition& pos) const;

    bool setCost(const CellPosition& pos, uint8_t cost);

    void reset();

private:
    // Fixed maze dimensions.
    static constexpr unsigned int WIDTH = 16;
    static constexpr unsigned int HEIGHT = 16;

    // Maze cells indexed as cells[x][y].
    Cell cells[WIDTH][HEIGHT]{};
};