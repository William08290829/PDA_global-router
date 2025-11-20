#include "Router.hpp"

Router::Router(Graph& g) : graph_(g){}

double mDist(int x1, int y1, int x2, int y2) {
    return std::abs(x1 - x2) + std::abs(y1 - y2);
}

int Router::getTotalOverflow(const Graph& graph) {
    int totalOverflow = 0;
    // Check horizontal edges
    for (int y = 0; y < graph.height; y++) {
        for (int x = 0; x < graph.width - 1; x++) {
            const Edge& edge = graph.h_edges[y][x];
            if (edge.demand > edge.capacity) {
                totalOverflow += (edge.demand - edge.capacity);
            }
        }
    }
    // Check vertical edges
    for (int y = 0; y < graph.height - 1; y++) {
        for (int x = 0; x < graph.width; x++) {
            const Edge& edge = graph.v_edges[y][x];
            if (edge.demand > edge.capacity) {
                totalOverflow += (edge.demand - edge.capacity);
            }
        }
    }
    return totalOverflow;
}

Edge* Router::getEdge(int x1, int y1, int x2, int y2) {
    if (x1 == x2) {
        // Vertical edge
        int minY = std::min(y1, y2);
        return &graph_.v_edges[minY][x1];
    } else if (y1 == y2) {
        // Horizontal edge
        int minX = std::min(x1, x2);
        return &graph_.h_edges[y1][minX];
    }
    return nullptr; // Invalid edge
}

double calCost(Edge* edge, double gCost, double hCost) {
    double his = edge->historyCost;
    if (edge->overflow()) {
        his++;
    }
    double penalty = std::pow(static_cast<double>(edge->demand + 1) / edge->capacity, 5);
    return gCost + hCost + penalty * his;
}

void Router::tracePath(Net& net) {
    cell* current = cellGraph[net.pins[1].y][net.pins[1].x];
    net.edges.clear();
    while (current->parent != nullptr) {
        // record the path in the net's edges
        Edge* edge = getEdge(current->x, current->y,
                              current->parent->x,
                              current->parent->y);
        edge->demand += 1;
        edge->netIds.push_back(net.id);
        net.edges.push_back(*edge);

        current = current->parent;
    }
}

void Router::aStarScearch(Net& net) {
    //  A* routing algorithm implementation
    Pin& src = net.pins[0];
    Pin& dest = net.pins[1];
    if (src.x == dest.x && src.y == dest.y) return;

    std::vector<std::vector<bool>> visited(graph_.height, std::vector<bool>(graph_.width, false));

    cell* startCell = new cell(src.x, src.y);
    startCell->cost = 0.0;
    cellGraph[src.y][src.x] = startCell;

    // Open list for A* (min-heap based on cost)
    std::set<cell*, CellCostCompare> pqueue;
    pqueue.insert(startCell);

    bool foundDest = false;
    while(!pqueue.empty()) {
        cell* currentCell = *pqueue.begin();
        pqueue.erase(pqueue.begin());

        int x = currentCell->x;
        int y = currentCell->y;
        visited[y][x] = true;

        // Check if destination is reached
        if (x == dest.x && y == dest.y) { foundDest = true; break; }

        // Explore neighbors (up, down, left, right)
        std::vector<std::pair<int, int>> directions = {{0,1}, {1,0}, {0,-1}, {-1,0}};
        for (auto& dir : directions) {
            int newX = x + dir.first;
            int newY = y + dir.second;

            // Check bounds
            if (newX < 0 || newX >= graph_.width || newY < 0 || newY >= graph_.height) {
                continue;
            }

            if (!visited[newY][newX]) {
                Edge* edge = getEdge(x, y, newX, newY);
                double gNew = currentCell->cost + 1.0; // Assuming uniform cost
                double hNew = mDist(newX, newY, dest.x, dest.y);
                double costNew = calCost(edge, gNew, hNew);
                cell* neighborCell = cellGraph[newY][newX];

                if (neighborCell == nullptr) {
                    neighborCell = new cell(newX, newY);
                    cellGraph[newY][newX] = neighborCell;
                }

                if (gNew < neighborCell->gCost) {
                    neighborCell->gCost = gNew;
                    neighborCell->hCost = hNew;
                    neighborCell->cost = costNew;
                    neighborCell->parent = currentCell;

                    pqueue.insert(neighborCell);
                }
            }
        }
    }
    return;
}

void Router::run(Graph& graph) {
    // Routing algorithm implementation goes here
    // This is a placeholder for the actual routing logic
    std::cout << "[Router] Initial Routing started." << std::endl;
    for (auto& net : graph.nets) {
        std::cout << "Routing net: " << net.name << " with ID: " << net.id << std::endl;
        cellGraph = std::vector<std::vector<cell*>>(graph_.height, std::vector<cell*>(graph_.width, nullptr));
        aStarScearch(net);
        tracePath(net);
    }
    std::cout << "[Router] Initial Routing completed." << std::endl;
    int totalOverflow = getTotalOverflow(graph);
    std::cout << "[Router] Total Overflow after initial routing: " << totalOverflow << "\n";
}
