#pragma once
#include "../Structure/Structure.hpp"
#include "../Timer/Timer.hpp"
#include <vector>
#include <iostream>
#include <cfloat>
#include <set>
#include <cmath>  

class Router {
public:
    Router(Graph& g);
    void run(Graph& graph);
    int getTotalOverflow(const Graph& graph);

private:
    Graph& graph_;
    struct cell {
        int x;
        int y;
        double gCost; // Cost from start to this cell
        double hCost; // Heuristic cost to destination
        double cost;
        cell* parent; // Pointer to parent cell for path reconstruction

        cell(int x_val, int y_val)
            : x(x_val), y(y_val), gCost(FLT_MAX), hCost(FLT_MAX), cost(FLT_MAX), parent(nullptr) {};
    };

    struct CellCostCompare {
        bool operator()(const cell* a, const cell* b) const {
            if (a->cost == b->cost) {
                if (a->x == b->x) return a->y < b->y;
                return a->x < b->x;
            }
            return a->cost < b->cost;
        }
    };

    std::vector<std::vector<cell*>> cellGraph;

    Edge* getEdge(int x1, int y1, int x2, int y2);
    void aStarScearch(Net& net);
    void tracePath(Net& net);
};
