#include "Maze.h"
#include <cstdlib>
#include <ctime>
#include <climits>
#include <iostream>
#include <functional>

Maze::Maze(int w, int h)
    : width_(w), height_(h),
    pq_(CompareNode())
{
    srand((unsigned int)time(NULL));
    Regenerate();
}

void Maze::Regenerate()
{
    GenerateByDigging();

    Point s = FindRoadCell();
    Point g = FindRoadCell();

    startX_ = s.x;
    startY_ = s.y;
    goalX_ = g.x;
    goalY_ = g.y;

    cells_[startY_][startX_].type = START;
    cells_[goalY_][goalX_].type = GOAL;

    while (!bfsQueue_.empty()) bfsQueue_.pop();
    while (!pq_.empty()) pq_.pop();

    isSearching_ = false;
    goalFound_ = false;
}


void Maze::GenerateByDigging()
{
    cells_.assign(height_, std::vector<Cell>(width_));

    for (int y = 0; y < height_; y++)
    {
        for (int x = 0; x < width_; x++)
        {
            cells_[y][x].type = WALL;
            cells_[y][x].parent = { -1, -1 };
            cells_[y][x].distance = 0;
            cells_[y][x].visitOrder = -1;
            cells_[y][x].fixed = false;

            //セルごとに異なるコストを設定（1～5）
            cells_[y][x].cost = 1 + (rand() % 5);
        }
    }

    const int dx[4] = { 1, 0, -1, 0 };
    const int dy[4] = { 0, 1, 0, -1 };

    std::function<void(int, int)> dig = [&](int x, int y)
        {
            cells_[y][x].type = ROAD;

            int dir[4] = { 0, 1, 2, 3 };
            // Fisher-Yates シャッフル
            for (int i = 3; i > 0; i--)
                std::swap(dir[i], dir[rand() % (i + 1)]);

            for (int i = 0; i < 4; i++)
            {
                int nx = x + dx[dir[i]] * 2;
                int ny = y + dy[dir[i]] * 2;

                if (!IsInside(nx, ny)) continue;
                if (cells_[ny][nx].type != WALL) continue;

                // 移動先への通路も掘る
                cells_[y + dy[dir[i]]][x + dx[dir[i]]].type = ROAD;
                dig(nx, ny);
            }
        };

    dig(1, 1);
}


void Maze::InitSearch(SearchAlgorithm algo)
{
    currentAlgo_ = algo;
    isSearching_ = true;
    goalFound_ = false;
    visitCounter_ = 0;

    // キューをクリア
    while (!pq_.empty()) pq_.pop();
    while (!bfsQueue_.empty()) bfsQueue_.pop();

    // 全セルを未探索状態に初期化
    for (int y = 0; y < height_; y++)
    {
        for (int x = 0; x < width_; x++)
        {
            cells_[y][x].distance = INT_MAX;
            cells_[y][x].visitOrder = -1;
            cells_[y][x].fixed = false;

            // 探索ビジュアルをリセット（元のタイプに戻す）
            if (cells_[y][x].type == SEARCH) {
                cells_[y][x].type = ROAD;
            }
            if (cells_[y][x].type == PATH) {
                cells_[y][x].type = ROAD;
            }
        }
    }

    // スタート地点の初期化
    cells_[startY_][startX_].type = START;
    cells_[startY_][startX_].distance = 0;
    cells_[goalY_][goalX_].type = GOAL;

    // アルゴリズムごとにキューを初期化
    if (algo == SEARCH_BFS) {
        bfsQueue_.push({ startX_, startY_, 0 });
    }
    else {
        pq_.push({ startX_, startY_, 0 });
    }
}


bool Maze::StepSearch()
{
    // BFS の場合
    if (currentAlgo_ == SEARCH_BFS)
    {
        if (bfsQueue_.empty()) {
            isSearching_ = false;
            return false;
        }

        Node cur = bfsQueue_.front();
        bfsQueue_.pop();

        Cell& current = cells_[cur.y][cur.x];

        // 既に確定済みならスキップ
        if (current.fixed) return false;

        current.fixed = true;
        current.visitOrder = visitCounter_++;

        // ゴール到達判定
        if (cur.x == goalX_ && cur.y == goalY_)
        {
            // 親をたどって経路を記録
            Point p = { goalX_, goalY_ };
            while (!(p.x == startX_ && p.y == startY_))
            {
                if (cells_[p.y][p.x].type != GOAL) {
                    cells_[p.y][p.x].type = PATH;
                }
                p = cells_[p.y][p.x].parent;
            }
            isSearching_ = false;
            goalFound_ = true;
            return true;
        }

        static const int dx[4] = { 1, -1, 0, 0 };
        static const int dy[4] = { 0, 0, 1, -1 };

        // 隣接セルを探索
        for (int i = 0; i < 4; i++) {
            int nx = cur.x + dx[i];
            int ny = cur.y + dy[i];

            if (!IsInside(nx, ny) || cells_[ny][nx].type == WALL) continue;

            Cell& next = cells_[ny][nx];
            if (next.fixed) continue;

            // BFS: 全て距離 1 で扱う（セルのコストを無視）
            int newDist = current.distance + 1;

            if (newDist < next.distance) {
                next.distance = newDist;
                next.parent = { cur.x, cur.y };

                // 探索中のセルを視覚的に表示
                if (next.type == ROAD) {
                    next.type = SEARCH;
                }

                bfsQueue_.push({ nx, ny, 0 });
            }
        }
        return false;
    }

    // ダイクストラ/ A* の場合 
    else
    {
        if (pq_.empty()) {
            isSearching_ = false;
            return false;
        }

        Node cur = pq_.top();
        pq_.pop();

        Cell& current = cells_[cur.y][cur.x];

        // 既に確定済みならスキップ
        if (current.fixed) return false;

        current.fixed = true;
        current.visitOrder = visitCounter_++;

        // ゴール到達判定
        if (cur.x == goalX_ && cur.y == goalY_)
        {
            // 親をたどって経路を記録
            Point p = { goalX_, goalY_ };
            while (!(p.x == startX_ && p.y == startY_))
            {
                if (cells_[p.y][p.x].type != GOAL) {
                    cells_[p.y][p.x].type = PATH;
                }
                p = cells_[p.y][p.x].parent;
            }
            isSearching_ = false;
            goalFound_ = true;
            return true;
        }

        static const int dx[4] = { 1, -1, 0, 0 };
        static const int dy[4] = { 0, 0, 1, -1 };

        // 隣接セルを探索
        for (int i = 0; i < 4; i++) {
            int nx = cur.x + dx[i];
            int ny = cur.y + dy[i];

            if (!IsInside(nx, ny) || cells_[ny][nx].type == WALL) continue;

            Cell& next = cells_[ny][nx];
            if (next.fixed) continue;

            // セルのコストを使用
            int weight = next.cost;
            int newDist = current.distance + weight;

            // Dijkstra: g(n) だけで比較
            // A*: f(n) = g(n) + h(n) で比較
            int comparisonDist = newDist;

            if (currentAlgo_ == SEARCH_ASTAR) {
                // A*: ヒューリスティックを含めた f(n) で比較
                int h = std::abs(nx - goalX_) + std::abs(ny - goalY_);
                comparisonDist = newDist + h;
            }

            // ダイクストラ と A* で異なる比較を行う
            if (comparisonDist < next.distance) {
                next.distance = comparisonDist;  
                next.parent = { cur.x, cur.y };

                // 探索中のセルを視覚的に表示
                if (next.type == ROAD) {
                    next.type = SEARCH;
                }

                // 優先度キューに追加（どちらも同じ値を使う）
                pq_.push({ nx, ny, comparisonDist });
            }
        }
        return false;
    }
}


bool Maze::IsInside(int x, int y) const
{
    return x >= 0 && y >= 0 && x < width_ && y < height_;
}


Point Maze::FindRoadCell()
{
    while (true)
    {
        int x = rand() % width_;
        int y = rand() % height_;

        if (cells_[y][x].type == ROAD)
            return { x, y };
    }
}


bool Maze::IsWall(int x, int y) const
{
    return x < 0 || y < 0 || x >= width_ || y >= height_
        || cells_[y][x].type == WALL;
}