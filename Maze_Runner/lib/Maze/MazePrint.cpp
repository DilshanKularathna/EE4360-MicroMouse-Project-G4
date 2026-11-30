#include "MazePrint.h"

// One horizontal line: the given side of every cell in row y.
static void printEdgeRow(const Maze &maze, Print &out, uint8_t y, uint8_t dir) {
    for (uint8_t x = 0; x < maze.size(); x++) {
        uint8_t cell = maze.cellAt(x, y);
        out.print('+');
        if (maze.hasWall(cell, dir))      out.print(F("---"));
        else if (maze.isKnown(cell, dir)) out.print(F("   "));
        else                              out.print(F(" . "));
    }
    out.println('+');
}

static char sideChar(const Maze &maze, uint8_t cell, uint8_t dir) {
    if (maze.hasWall(cell, dir)) return '|';
    return maze.isKnown(cell, dir) ? ' ' : ':';
}

void printMaze(const Maze &maze, Print &out) {
    for (int8_t y = maze.size() - 1; y >= 0; y--) {
        printEdgeRow(maze, out, y, DIR_NORTH);
        out.print(sideChar(maze, maze.cellAt(0, y), DIR_WEST));
        for (uint8_t x = 0; x < maze.size(); x++) {
            uint8_t cell = maze.cellAt(x, y);
            out.print(' ');
            if (cell == maze.goal())       out.print('G');
            else if (!maze.isVisited(cell)) out.print('x');
            else                           out.print(' ');
            out.print(' ');
            out.print(sideChar(maze, cell, DIR_EAST));
        }
        out.println();
    }
    printEdgeRow(maze, out, 0, DIR_SOUTH);
}

void printRoute(const Move moves[], int count, Print &out) {
    if (count < 0) {
        out.println(F("no known route"));
        return;
    }
    for (int i = 0; i < count; i++) {
        if (moves[i].turn == 1)       out.print(F("R "));
        else if (moves[i].turn == -1) out.print(F("L "));
        else if (moves[i].turn == 2)  out.print(F("B "));
        out.print('F');
        out.print(moves[i].cells);
        out.print(' ');
    }
    out.println();
}
