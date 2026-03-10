#pragma once
#include <vector>
#include <queue>

struct Point
{
	int x, y;
};

enum CellType
{
	WALL,
	ROAD,
	SEARCH,
	START,
	GOAL,
	PATH
};


enum SearchAlgorithm
{
	SEARCH_BFS,
	SEARCH_DIJKSTRA,
	SEARCH_ASTAR
};

struct Cell
{
	CellType type;
	int cost;
	Point parent;
	int distance;
	int visitOrder;
	bool fixed = false;
};

struct Node
{
	int x, y;
	int cost;
};


struct CompareNode
{
	bool operator()(const Node& a, const Node& b) const
	{
		return a.cost > b.cost;  // è¨Ç≥Ç¢costÇóDêÊ
	}
};

class Maze
{
public:
	Maze(int w, int h);

	void GenerateByDigging();
	void Regenerate();

	void InitSearch(SearchAlgorithm algo);
	bool StepSearch();

	bool IsSearching() const { return isSearching_; }
	bool IsGoalFound() const { return goalFound_; }
	bool IsInside(int x, int y) const;
	int GetWidth() const { return width_; }
	int GetHeight() const { return height_; }
	const Cell& GetCell(int x, int y) const { return cells_[y][x]; }
	Point FindRoadCell();

private:
	bool IsWall(int x, int y) const;

	int width_, height_;
	std::vector<std::vector<Cell>> cells_;

	std::queue<Node> bfsQueue_;
	std::priority_queue<Node, std::vector<Node>, CompareNode> pq_;

	SearchAlgorithm currentAlgo_;
	bool isSearching_;
	bool goalFound_;
	int visitCounter_;

	int startX_, startY_;
	int goalX_, goalY_;
};


