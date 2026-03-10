#include "DrawMaze.h"
#include "DxLib.h"

static const int CELL = 20;

void DrawMaze(const Maze& maze)
{
    for (int y = 0; y < maze.GetHeight(); y++)
    {
        for (int x = 0; x < maze.GetWidth(); x++)
        {
            int color;
            switch (maze.GetCell(x, y).type)
            {
            case WALL:  color = GetColor(40, 40, 40); break;
            case ROAD:  color = GetColor(180, 0, 0); break;
            case SEARCH:color = GetColor(80, 80, 255); break;
            case START: color = GetColor(0, 255, 0); break;
            case GOAL:  color = GetColor(255, 255, 0); break;
            default:    color = GetColor(255, 255, 255);
            }

            DrawBox(x * CELL, y * CELL,
                (x + 1) * CELL, (y + 1) * CELL,
                color, TRUE);

            // ’TõÏ‚Ýƒ}ƒX‚É”Ô†‚ð•`‰æ
            const Cell& cell = maze.GetCell(x, y);

            if (cell.visitOrder != -1)
            {
                DrawFormatString(
                    x * CELL + 4,
                    y * CELL + 2,
                    GetColor(255, 255, 255),
                    "%d",
                    cell.visitOrder
                );
            }
        }
    }
}
