#include "Maze.h"

Maze::Maze()
{
    reset();
}


bool Maze::isValid(const CellPosition& pos)
{
    // Check whether the position is inside the maze boundaries.
    return (pos.x >= 0 && pos.x < WIDTH && pos.y >= 0 && pos.y < HEIGHT);
}

QueryResult Maze::hasWall(const CellPosition& pos, const Direction dir) const
{
    if (!isValid(pos) || !Directions::isValid(dir)) return QueryResult::Invalid;

    // A wall must be known before its existence can be determined.
    if (!(cells[pos.x][pos.y].known & dir)) return QueryResult::Invalid;

    return (cells[pos.x][pos.y].walls & dir) ? QueryResult::True : QueryResult::False;
}

bool Maze::setWall(const CellPosition& pos, const Direction dir)
{
    if (!isValid(pos) || !Directions::isValid(dir)) return false;

    // Ensure the neighboring cell exists before modifying either cell.
    switch (dir)
    {
    case NORTH:
        if (pos.y + 1 >= HEIGHT) return false;

        cells[pos.x][pos.y].walls |= NORTH;
        cells[pos.x][pos.y].known |= NORTH;

        cells[pos.x][pos.y + 1].walls |= SOUTH;
        cells[pos.x][pos.y + 1].known |= SOUTH;
        return true;

    case SOUTH:
        if (pos.y == 0) return false;

        cells[pos.x][pos.y].walls |= SOUTH;
        cells[pos.x][pos.y].known |= SOUTH;

        cells[pos.x][pos.y - 1].walls |= NORTH;
        cells[pos.x][pos.y - 1].known |= NORTH;
        return true;

    case EAST:
        if (pos.x + 1 >= WIDTH) return false;

        cells[pos.x][pos.y].walls |= EAST;
        cells[pos.x][pos.y].known |= EAST;

        cells[pos.x + 1][pos.y].walls |= WEST;
        cells[pos.x + 1][pos.y].known |= WEST;
        return true;

    case WEST:
        if (pos.x == 0) return false;

        cells[pos.x][pos.y].walls |= WEST;
        cells[pos.x][pos.y].known |= WEST;

        cells[pos.x - 1][pos.y].walls |= EAST;
        cells[pos.x - 1][pos.y].known |= EAST;
        return true;
    }

    return false;
}

QueryResult Maze::isKnown(const CellPosition& pos, const Direction dir) const
{
    if (!isValid(pos) || !Directions::isValid(dir)) return QueryResult::Invalid;

    // Check whether this wall has already been discovered.
    return (cells[pos.x][pos.y].known & dir) ? QueryResult::True : QueryResult::False;
}

bool Maze::setOpen(const CellPosition& pos, const Direction dir)
{
    if (!isValid(pos) || !Directions::isValid(dir)) return false;

    // Ensure the neighboring cell exists before modifying either cell.
    switch (dir)
    {
    case NORTH:
        if (pos.y + 1 >= HEIGHT) return false;

        cells[pos.x][pos.y].walls &= ~NORTH;
        cells[pos.x][pos.y].known |= NORTH;

        cells[pos.x][pos.y + 1].walls &= ~SOUTH;
        cells[pos.x][pos.y + 1].known |= SOUTH;
        return true;

    case SOUTH:
        if (pos.y == 0) return false;

        cells[pos.x][pos.y].walls &= ~SOUTH;
        cells[pos.x][pos.y].known |= SOUTH;

        cells[pos.x][pos.y - 1].walls &= ~NORTH;
        cells[pos.x][pos.y - 1].known |= NORTH;
        return true;

    case EAST:
        if (pos.x + 1 >= WIDTH) return false;

        cells[pos.x][pos.y].walls &= ~EAST;
        cells[pos.x][pos.y].known |= EAST;

        cells[pos.x + 1][pos.y].walls &= ~WEST;
        cells[pos.x + 1][pos.y].known |= WEST;
        return true;

    case WEST:
        if (pos.x == 0) return false;

        cells[pos.x][pos.y].walls &= ~WEST;
        cells[pos.x][pos.y].known |= WEST;

        cells[pos.x - 1][pos.y].walls &= ~EAST;
        cells[pos.x - 1][pos.y].known |= EAST;
        return true;
    }

    return false;
}

QueryResult Maze::isVisited(const CellPosition& pos) const
{
    if (!isValid(pos)) return QueryResult::Invalid;

    // Return whether the cell has been visited, provided the position is valid.
    return (cells[pos.x][pos.y].visited ? QueryResult::True : QueryResult::False);
}

bool Maze::markVisited(const CellPosition& pos)
{
    if (isValid(pos))
    {
        cells[pos.x][pos.y].visited = true;
        return true;
    }
    return false;
}

uint8_t Maze::getCost(const CellPosition& pos) const
{
    // UINT8_MAX is used as a sentinel value to indicate an invalid position.
    if (!isValid(pos)) return UINT8_MAX;

    return cells[pos.x][pos.y].cost;
 }

bool Maze::setCost(const CellPosition& pos, const uint8_t cost)
{
    if (isValid(pos))
    {
        cells[pos.x][pos.y].cost = cost;
        return true;
    }

    return false;
}

void Maze::reset()
{
    // Clear all cell data and restore the default state.
    for (unsigned int y = 0; y < HEIGHT; y++)
    {
        for (unsigned int x = 0; x < WIDTH; x++)
        {
            cells[x][y] = Cell{};
        }
    }

    // Add the outer boundary walls.
    // These walls are also marked as known because they are always present.

for (unsigned int y = 0; y < HEIGHT; y++)
{
    cells[0][y].walls |= WEST;
    cells[0][y].known |= WEST;
    cells[WIDTH - 1][y].walls |= EAST;
    cells[WIDTH - 1][y].known |= EAST;
}

for (unsigned int x = 0; x < WIDTH; x++)
{
    cells[x][0].walls |= SOUTH;
    cells[x][0].known |= SOUTH;
    cells[x][HEIGHT - 1].walls |= NORTH;
    cells[x][HEIGHT - 1].known |= NORTH;
}
}