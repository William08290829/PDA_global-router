#include "Router.hpp"

Router::Router(Graph& g, uint32_t seed) : graph_(g), rng_(seed){}

void Router::clearCellGraph(std::vector<std::vector<cell*>>& cellGraph) {
    for (auto& row : cellGraph) {
        for (cell* c : row) {
            delete c;
        }
    }
    cellGraph.clear();
}
void Router::clearCellGraph(std::vector<std::vector<simpleCell*>>& cellGraph) {
    for (auto& row : cellGraph) {
        for (simpleCell* c : row) {
            delete c;
        }
    }
    cellGraph.clear();
}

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

double Router::calCost(Edge* edge, double gCost, double hCost, int iteration) {
    iteration = iteration + 1;
    // int k2 = 1.5;
    double his = edge->historyCost;
    if (edge->demand + 1 > edge->capacity) {
        his++;
    }
    if (his < 1.0) his = 1.0;
    // double amplify = (iteration * k2) / (iteration * k2 - (his - 1));
    double amplify = 1.0;
    int k1 = 3;
    if (graph_.width * graph_.height > 200 * 200) { amplify = 2.0; k1 = 2; }

    double penalty = std::pow(static_cast<double>(edge->demand + 1) / edge->capacity * amplify, k1);
    return gCost + hCost + penalty * his;
}
double calSimpleCost(Edge* edge) {
    if (edge->demand + 1 > edge->capacity) {
        return 1.0;
    }
    return 0.0;
}

void Router::tracePath(Net& net, std::vector<std::vector<cell*>>& cellGraph) {
    // int sx = net.pins[0].x;
    // int sy = net.pins[0].y;
    int dx = net.pins[1].x;
    int dy = net.pins[1].y;

    cell* current = cellGraph[dy][dx];
    net.edges.clear();
    net.path.clear();

    std::vector<cell*> stack;
    stack.reserve(graph_.width + graph_.height);
    while (current != nullptr) {
        stack.push_back(current);
        current = current->parent;
    }

    cell* prev = nullptr;
    for (int i = (int)stack.size() - 1; i >= 0; i--) {
        cell* cur = stack[i];
        net.path.emplace_back(cur->x, cur->y);
        
        if (prev != nullptr) {
            Edge* edge = getEdge(prev->x, prev->y, cur->x, cur->y);
            edge->demand += 1;
            edge->netIds.push_back(net.id);
            net.edges.push_back(edge);
        }
        prev = cur;
    }
}
void Router::tracePath(Net& net, std::vector<std::vector<simpleCell*>>& cellGraph) {
    // int sx = net.pins[0].x;
    // int sy = net.pins[0].y;
    int dx = net.pins[1].x;
    int dy = net.pins[1].y;

    simpleCell* current = cellGraph[dy][dx];
    net.edges.clear();
    net.path.clear();

    std::vector<simpleCell*> stack;
    stack.reserve(graph_.width + graph_.height);
    while (current != nullptr) {
        stack.push_back(current);
        current = current->parent;
    }

    simpleCell* prev = nullptr;
    for (int i = (int)stack.size() - 1; i >= 0; i--) {
        simpleCell* cur = stack[i];
        net.path.emplace_back(cur->x, cur->y);
        
        if (prev != nullptr) {
            Edge* edge = getEdge(prev->x, prev->y, cur->x, cur->y);
            edge->demand += 1;
            edge->netIds.push_back(net.id);
            net.edges.push_back(edge);
        }
        prev = cur;
    }
}

void Router::aStarScearch(Net& net, std::vector<std::vector<cell*>>& cellGraph, int iteration) {
    //  A* routing algorithm implementation
    Pin& src = net.pins[0];
    Pin& dest = net.pins[1];
    if (src.x == dest.x && src.y == dest.y) return;

    std::vector<std::vector<bool>> visited(graph_.height, std::vector<bool>(graph_.width, false));

    cell* startCell = new cell(src.x, src.y);
    startCell->gCost = 0.0;
    startCell->hCost = 0.0;
    startCell->cost = 0.0;
    cellGraph[src.y][src.x] = startCell;

    // Open list for A* (min-heap based on cost)
    std::priority_queue<std::pair<double, cell*>, std::vector<std::pair<double, cell*>>, PairCompare> pqueue;
    pqueue.push(std::make_pair(0.0, startCell));

    // bool foundDest = false;
    while(!pqueue.empty()) {
        double topCost = pqueue.top().first;
        cell* currentCell = pqueue.top().second;
        pqueue.pop();

        if (currentCell->cost != topCost) {
            continue; // Skip if this cell has been updated with a lower cost
        }

        int x = currentCell->x;
        int y = currentCell->y;
        visited[y][x] = true;

        // Check if destination is reached
        if (x == dest.x && y == dest.y) { 
            // foundDest = true; 
            break; 
        }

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
                cell* neighborCell = cellGraph[newY][newX];
                Edge* edge = getEdge(x, y, newX, newY);
                
                double gNew = currentCell->gCost + 1.0; // Assuming uniform cost
                double hNew = mDist(newX, newY, dest.x, dest.y);
                double costNew = calCost(edge, gNew, hNew, iteration);

                if (neighborCell == nullptr) {
                    neighborCell = new cell(newX, newY);
                    cellGraph[newY][newX] = neighborCell;
                }

                if (costNew < neighborCell->cost) {
                    neighborCell->gCost = gNew;
                    neighborCell->hCost = hNew;
                    neighborCell->cost = costNew;
                    neighborCell->parent = currentCell;

                    pqueue.push(std::make_pair(costNew, neighborCell));
                }
            }
        }
    }
    return;
}

void Router::MainStage(int iteration) {
    // Find all overflowed edges
    std::vector<Edge*> overflowEdges;
    overflowEdges.reserve(graph_.width * graph_.height * 2);
    for (int y = 0; y < graph_.height; y++) {
        for (int x = 0; x < graph_.width - 1; x++) {
            Edge& edge = graph_.h_edges[y][x];
            if (edge.overflow()) {
                edge.historyCost += 1.0;
                overflowEdges.push_back(&edge); 
            }
        }
    }
    for (int y = 0; y < graph_.height - 1; y++) {
        for (int x = 0; x < graph_.width; x++) {
            Edge& edge = graph_.v_edges[y][x];
            if (edge.overflow()) {
                edge.historyCost += 1.0;
                overflowEdges.push_back(&edge);
            }
        }
    }

    // sort overflowEdges by demand - capacity descending
    std::sort(overflowEdges.begin(), overflowEdges.end(), [](Edge* a, Edge* b) {
        return (a->demand - a->capacity) > (b->demand - b->capacity);
    });

    // Reroute overflowed nets
    std::unordered_set<int> reroutedNetsSet;
    std::vector<int> reroutedNets;
    for (auto& edge : overflowEdges) {
        reroutedNetsSet.insert(edge->netIds.begin(), edge->netIds.end());
    }
    reroutedNets.assign(reroutedNetsSet.begin(), reroutedNetsSet.end());
    std::shuffle(reroutedNets.begin(), reroutedNets.end(), rng_);
    for (auto& netId : reroutedNets) {
        Net& net = graph_.nets[netId];

        // Remove current path's demand
        for (auto& e : net.edges) {
            e->demand -= 1;
            e->netIds.erase(std::remove(e->netIds.begin(), e->netIds.end(), net.id), e->netIds.end());
        }
        net.edges.clear();
        net.path.clear();

        // Reroute the net
        std::vector<std::vector<cell*>> cellGraph(graph_.height, std::vector<cell*>(graph_.width, nullptr));
        aStarScearch(net, cellGraph, iteration);
        tracePath(net, cellGraph);
        clearCellGraph(cellGraph);
    }
}

void Router::nonoverflowSearch(Net& net, std::vector<std::vector<simpleCell*>>& cellGraph) {
    // Similar to aStarScearch but only consider non-overflow edges
    Pin& src = net.pins[0];
    Pin& dest = net.pins[1];
    if (src.x == dest.x && src.y == dest.y) return;

    std::vector<std::vector<bool>> visited(graph_.height, std::vector<bool>(graph_.width, false));

    simpleCell* startCell = new simpleCell(src.x, src.y);
    startCell->cost = 0.0;
    cellGraph[src.y][src.x] = startCell;

    // Open list for A* (min-heap based on cost)
    std::priority_queue<std::pair<double, simpleCell*>, std::vector<std::pair<double, simpleCell*>>, SimplePairCompare> pqueue;
    pqueue.push(std::make_pair(0.0, startCell));

    // bool foundDest = false;
    while(!pqueue.empty()) {
        double topCost = pqueue.top().first;
        simpleCell* currentCell = pqueue.top().second;
        pqueue.pop();

        if (currentCell->cost != topCost) {
            continue; // Skip if this cell has been updated with a lower cost
        }

        int x = currentCell->x;
        int y = currentCell->y;
        visited[y][x] = true;

        // Check if destination is reached
        if (x == dest.x && y == dest.y) { 
            // foundDest = true; 
            break; 
        }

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
                double costNew = currentCell->cost + calSimpleCost(edge);
                simpleCell* neighborCell = cellGraph[newY][newX];

                if (neighborCell == nullptr) {
                    neighborCell = new simpleCell(newX, newY);
                    cellGraph[newY][newX] = neighborCell;
                }

                if (costNew < neighborCell->cost) {
                    neighborCell->cost = costNew;
                    neighborCell->parent = currentCell;

                    pqueue.push(std::make_pair(costNew, neighborCell));
                }
            }
        }
    }
    return;
}

void Router::RefinementStage() {
    // Find all overflowed edges
    std::vector<Edge*> overflowEdges;
    overflowEdges.reserve(graph_.width * graph_.height * 2);
    for (int y = 0; y < graph_.height; y++) {
        for (int x = 0; x < graph_.width - 1; x++) {
            Edge& edge = graph_.h_edges[y][x];
            if (edge.overflow()) {
                edge.historyCost += 1.0;
                overflowEdges.push_back(&edge); 
            }
        }
    }
    for (int y = 0; y < graph_.height - 1; y++) {
        for (int x = 0; x < graph_.width; x++) {
            Edge& edge = graph_.v_edges[y][x];
            if (edge.overflow()) {
                edge.historyCost += 1.0;
                overflowEdges.push_back(&edge);
            }
        }
    }

    // sort overflowEdges by demand - capacity descending
    std::sort(overflowEdges.begin(), overflowEdges.end(), [](Edge* a, Edge* b) {
        return (a->demand - a->capacity) > (b->demand - b->capacity);
    });

    // Reroute overflowed nets
    std::unordered_set<int> reroutedNetsSet;
    std::vector<int> reroutedNets;
    for (auto& edge : overflowEdges) {
        reroutedNetsSet.insert(edge->netIds.begin(), edge->netIds.end());
    }
    reroutedNets.assign(reroutedNetsSet.begin(), reroutedNetsSet.end());
    std::shuffle(reroutedNets.begin(), reroutedNets.end(), rng_);
    for (auto& netId : reroutedNets) {
        Net& net = graph_.nets[netId];

        // Remove current path's demand
        for (auto& e : net.edges) {
            e->demand -= 1;
            e->netIds.erase(std::remove(e->netIds.begin(), e->netIds.end(), net.id), e->netIds.end());
        }
        net.edges.clear();
        net.path.clear();

        // Reroute the net
        std::vector<std::vector<simpleCell*>> cellGraph(graph_.height, std::vector<simpleCell*>(graph_.width, nullptr));
        nonoverflowSearch(net, cellGraph);
        tracePath(net, cellGraph);
        clearCellGraph(cellGraph);
    }
}

void Router::run(Graph& graph) {
    // Routing algorithm implementation goes here
    // This is a placeholder for the actual routing logic
    std::cout << "[Router] Initial Routing started." << std::endl;

    std::vector<int> netOrder(graph.nets.size()); // 以HPWL排序net的ID
    std::iota(netOrder.begin(), netOrder.end(), 0);
    // std::sort(netOrder.begin(), netOrder.end(), [&](int a, int b) {
    //     return graph.nets[a].hpwl > graph.nets[b].hpwl; // Sort by HPWL descending
    // });

    for (auto& netId : netOrder) {
        Net& net = graph.nets[netId];
        // std::cout << "Routing net: " << net.name << " with ID: " << net.id << std::endl;
        std::vector<std::vector<cell*>> cellGraph(graph_.height, std::vector<cell*>(graph_.width, nullptr));
        aStarScearch(net, cellGraph);
        tracePath(net, cellGraph);
        clearCellGraph(cellGraph);
    }
    std::cout << "[Router] Initial Routing completed." << std::endl;
    int totalOverflow = getTotalOverflow(graph);
    std::cout << "[Router] Total Overflow after initial routing: " << totalOverflow << "\n";


    // Main Stage
    int iteration = 0, maxIterations = 150;
    while (totalOverflow > 0 && iteration < maxIterations) {
        std::cout << "[Router] Main Stage iteration " << iteration + 1 << "." << std::endl;
        MainStage(iteration);
        totalOverflow = getTotalOverflow(graph);
        std::cout << "[Router] Total Overflow after iteration " << iteration + 1 << ": " << totalOverflow << "\n";
        iteration++;
    }
    std::cout << "[Router] Main Stage completed."<< std::endl;

    // Refinement Stage
    if (totalOverflow != 0) {
        std::cout << "[Router] Refinement Stage started." << std::endl;
        iteration = 0; maxIterations = 50;
        while (totalOverflow > 0 && iteration < maxIterations) {
            std::cout << "[Router] Refinement Stage iteration " << iteration + 1 << "." << std::endl;
            RefinementStage();
            totalOverflow = getTotalOverflow(graph);
            std::cout << "[Router] Total Overflow after iteration " << iteration + 1 << ": " << totalOverflow << "\n";
            iteration++;
        }
        std::cout << "[Router] Refinement Stage completed."<< std::endl;
    }
    
}
