#include "DxLib.h"
#include "Maze.h"
#include "DrawMaze.h"



int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int)
{
    ChangeWindowMode(TRUE);
    SetGraphMode(840, 620, 32);
    DxLib_Init();
    SetDrawScreen(DX_SCREEN_BACK);

    Maze maze(41, 31);
    SearchAlgorithm algo = SEARCH_BFS;

    bool prevR = false;
    bool prevG = false;

    while (ProcessMessage() == 0)
    {
        ClearDrawScreen();

        // 1. 入力取得（そのまま残す）
        char key[256];
        GetHitKeyStateAll(key);

        bool nowR = key[KEY_INPUT_R];
        bool nowG = key[KEY_INPUT_G];

        // アルゴリズムの選択（探索中以外に切り替え可能にする
        if (!maze.IsSearching()) {
            if (key[KEY_INPUT_1]) algo = SEARCH_BFS;
            if (key[KEY_INPUT_2]) algo = SEARCH_DIJKSTRA;
            if (key[KEY_INPUT_3]) algo = SEARCH_ASTAR;
        }

        // 2. R：探索開始（そのまま残す。引数に現在のalgoを渡す）
        if (nowR && !prevR)
        {
            maze.InitSearch(algo);
        }

        // 3. G：迷路再生成（そのまま残す）
        if (nowG && !prevG)
        {
            maze.Regenerate();
        }

        // 4. 前回の状態を保存（そのまま残す）
        prevR = nowR;
        prevG = nowG;

        // 5. 更新：探索（そのまま残す）
        if (maze.IsSearching())
        {
            maze.StepSearch();
        }

        // 6. 描画（そのまま残す + 文字表示を追加）
        DrawMaze(maze);

        // 現在のモードを画面に表示（デバッグ用）
        unsigned int color = GetColor(255, 255, 255);
        if (algo == SEARCH_BFS)      DrawString(10, 10, "Mode: BFS (1)", color);
        if (algo == SEARCH_DIJKSTRA) DrawString(10, 10, "Mode: ダイクストラ (2)", color);
        if (algo == SEARCH_ASTAR)    DrawString(10, 10, "Mode: A* (3)", color);

        ScreenFlip();
    }
    DxLib_End();
    return 0;
}

