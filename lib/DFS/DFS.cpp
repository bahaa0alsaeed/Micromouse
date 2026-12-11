#include "DFS.h"
#include "RobotState.h"

DFS::DFS(Maze& maze, INavigation& navigation, IWallSensors& wallSensors)
    : maze(maze), navigation(navigation), wallSensors(wallSensors)
{
}

void DFS::updateWalls()
{
    // Read the walls relative to the robot's current orientation.
    bool front = wallSensors.wallFront();
    bool right = wallSensors.wallRight();
    bool left = wallSensors.wallLeft();


    // Convert relative sensor directions into absolute maze directions.
    Direction frontDir = robotDir;
    Direction rightDir = Directions::rightOf(robotDir);
    Direction leftDir  = Directions::leftOf(robotDir);
    Direction backDir  = Directions::opposite(robotDir);

    if (front)
        maze.setWall(robotPos, frontDir);
    else
        maze.setOpen(robotPos, frontDir);

    if (right)
        maze.setWall(robotPos, rightDir);
    else
        maze.setOpen(robotPos, rightDir);

    if (left)
        maze.setWall(robotPos, leftDir);
    else
        maze.setOpen(robotPos, leftDir);

    /*
     * The rear direction is the path through which
     * the robot came, so it is guaranteed to be open.
     */
    maze.setOpen(robotPos, backDir);
}

void DFS::turnTO(Direction dir)
{
    if (robotDir == dir)
        return;

    // Turn right when the target direction is immediately to the right.
    if (Directions::rightOf(robotDir) == dir)
    {
        navigation.turnRight();
        robotDir = dir;
        return;
    }

    // Turn left when the target direction is immediately to the left.
    if (Directions::leftOf(robotDir) == dir)
    {
        navigation.turnLeft();
        robotDir = dir;
        return;
    }

    // Turn around when the target direction is Directions::opposite to the current one.
    if (Directions::opposite(robotDir) == dir)
    {
        navigation.turnLeft();
        navigation.turnLeft();
        robotDir = dir;
        return;
    }
}

void DFS::explore()
{
    CellPosition newPos;

    // Mark the current cell as visited and discover its walls.
    maze.markVisited(robotPos);
    wallSensors.update();
    updateWalls();

    // Try every direction from the current cell.
    for (Direction dir : Directions::DIRECTIONS)
    {
        if (maze.isKnown(robotPos, dir) == QueryResult::False) continue;
        if (maze.hasWall(robotPos, dir) == QueryResult::True) continue;

        newPos = Directions::nextPosition(robotPos, dir);

        if (!maze.isValid(newPos)) continue;
        if (maze.isVisited(newPos) == QueryResult::True) continue;

        // Move to the unvisited neighboring cell.
        turnTO(dir);
        navigation.moveForward(1);
        robotPos = newPos;

        // Recursively explore the new cell.
        explore();

        /*
         * Backtrack to the previous cell after finishing
         * the exploration of this branch.
         */
        Direction backDir = Directions::opposite(dir);
        turnTO(backDir);
        robotPos = Directions::nextPosition(robotPos, robotDir);
        navigation.moveForward(1);

        // Update the maze again after returning to the cell.
        updateWalls();
    }
}
