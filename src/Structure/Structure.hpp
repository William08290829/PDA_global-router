#pragma once
// Structure/Structure.hpp

#include <string>
#include <vector>

struct Grid {
    int columns;
    int rows;
    int cap_x;
    int cap_y;
};

struct Pin {
    std::string name;
    int x, y;
};

struct Edge {
    int capacity;
    int demand;
    std::vector<int> netIds;  // IDs of nets using this edge
    double historyCost;

    bool overflow() const {
        return demand > capacity;
    }  
};

// path
struct Point {
    int x;
    int y;
    Point(int x_val = 0, int y_val = 0) : x(x_val), y(y_val) {}
};      

struct Net {
    std::string name;
    int id;
    int hpwl;
    std::vector<Pin> pins;  // size == 2
    std::vector<Point> path;
    std::vector<Edge*> edges;    // routing path edges
};



// Graph for routing
struct Graph {
    int width;   // Grid columns (x-axis)
    int height;  // Grid rows (y-axis)

    // h_edges[y][x] = edge between (x, y) and (x+1, y)
    std::vector<std::vector<Edge>> h_edges;

    // v_edges[y][x] = edge between (x, y) and (x, y+1)
    std::vector<std::vector<Edge>> v_edges;

    std::vector<Net> nets;

    Graph() = default;
    Graph(int w, int h)
        : width(w), height(h),
          h_edges(h, std::vector<Edge>(w > 0 ? w - 1 : 0)),
          v_edges(h > 0 ? h - 1 : 0, std::vector<Edge>(w)) {}
};