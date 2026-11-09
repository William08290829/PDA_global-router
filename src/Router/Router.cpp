#include "Router.hpp"

namespace {
const double INF = std::numeric_limits<double>::infinity();
// 鄰居方向：上、右、下、左（與原本 directions 的順序相同）
const int DX[4] = {0, 1, 0, -1};
const int DY[4] = {1, 0, -1, 0};
}

Router::Router(Graph& g, uint32_t seed) : graph_(g), rng_(seed) {
    size_t n = static_cast<size_t>(g.width) * g.height;
    gCost_.assign(n, INF);
    cost_.assign(n, INF);
    parent_.assign(n, -1);
    touched_.assign(n, 0);
    closed_.assign(n, 0);
    heap_.reserve(n);
}

// 開始新的一次搜尋：stamp 加一，舊資料自動視為無效
void Router::newSearch() {
    if (stamp_ == INT_MAX) {   // 幾乎不可能發生，但溢位時重置
        std::fill(touched_.begin(), touched_.end(), 0);
        std::fill(closed_.begin(), closed_.end(), 0);
        stamp_ = 0;
    }
    ++stamp_;
    heap_.clear();
}

// 本次搜尋第一次碰到某格時，把它初始化成「尚未到達」
void Router::touch(int i) {
    if (touched_[i] != stamp_) {
        touched_[i] = stamp_;
        gCost_[i] = INF;
        cost_[i] = INF;
        parent_[i] = -1;
    }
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

double Router::calEdgeCost(Edge* edge, int iteration) {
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

    // capacity 為 0 時以 1 代入，避免除以 0 得到 inf 讓這條邊變成「不能走」。
    // 這種邊仍會因 demand+1 > capacity 而被 his 加重懲罰，只有別無選擇時才會被使用。
    int cap = std::max(edge->capacity, 1);
    double penalty = std::pow(static_cast<double>(edge->demand + 1) / cap * amplify, k1);
    return 1.0 + penalty * his;
}
double calSimpleCost(Edge* edge) {
    if (edge->demand + 1 > edge->capacity) {
        return 1.0;
    }
    return 0.0;
}

// 從終點沿 parent 往回追，建立 net.path / net.edges 並更新 edge demand
void Router::tracePath(Net& net) {
    net.edges.clear();
    net.path.clear();

    int d = idx(net.pins[1].x, net.pins[1].y);
    // 本次搜尋沒有到達終點（或起點即終點）：沒有路徑
    if (touched_[d] != stamp_ || parent_[d] == -1) return;

    pathBuf_.clear();
    for (int c = d; c != -1; c = parent_[c]) {
        pathBuf_.push_back(c);
    }

    const int W = graph_.width;
    int prevX = -1, prevY = -1;
    for (int i = (int)pathBuf_.size() - 1; i >= 0; i--) {
        int x = pathBuf_[i] % W;
        int y = pathBuf_[i] / W;
        net.path.emplace_back(x, y);

        if (prevX != -1) {
            Edge* edge = getEdge(prevX, prevY, x, y);
            edge->demand += 1;
            edge->netIds.push_back(net.id);
            net.edges.push_back(edge);
        }
        prevX = x;
        prevY = y;
    }
}

void Router::aStarScearch(Net& net, int iteration) {
    //  A* routing algorithm implementation
    newSearch();   // 一定要在 early return 之前，tracePath 才不會讀到上一個 net 的資料
    const Pin& src = net.pins[0];
    const Pin& dest = net.pins[1];
    if (src.x == dest.x && src.y == dest.y) return;

    const int W = graph_.width;
    const int H = graph_.height;
    PairCompare cmp;

    int s = idx(src.x, src.y);
    touch(s);
    gCost_[s] = 0.0;
    cost_[s] = 0.0;
    heap_.emplace_back(0.0, s);

    while (!heap_.empty()) {
        std::pop_heap(heap_.begin(), heap_.end(), cmp);
        double topCost = heap_.back().first;
        int cur = heap_.back().second;
        heap_.pop_back();

        if (cost_[cur] != topCost) {
            continue; // Skip if this cell has been updated with a lower cost
        }

        int x = cur % W;
        int y = cur / W;
        closed_[cur] = stamp_;

        // Check if destination is reached
        if (x == dest.x && y == dest.y) break;

        // Explore neighbors (up, right, down, left)
        for (int d = 0; d < 4; d++) {
            int newX = x + DX[d];
            int newY = y + DY[d];
            if (newX < 0 || newX >= W || newY < 0 || newY >= H) continue;

            int nb = idx(newX, newY);
            if (closed_[nb] == stamp_) continue;

            Edge* edge = getEdge(x, y, newX, newY);
            double gNew = gCost_[cur] + calEdgeCost(edge, iteration);
            double costNew = gNew + mDist(newX, newY, dest.x, dest.y);

            touch(nb);
            if (costNew < cost_[nb]) {
                gCost_[nb] = gNew;
                cost_[nb] = costNew;
                parent_[nb] = cur;
                heap_.emplace_back(costNew, nb);
                std::push_heap(heap_.begin(), heap_.end(), cmp);
            }
        }
    }
}

// Similar to aStarScearch but only consider non-overflow edges
void Router::nonoverflowSearch(Net& net) {
    newSearch();
    const Pin& src = net.pins[0];
    const Pin& dest = net.pins[1];
    if (src.x == dest.x && src.y == dest.y) return;

    const int W = graph_.width;
    const int H = graph_.height;
    PairCompare cmp;

    int s = idx(src.x, src.y);
    touch(s);
    cost_[s] = 0.0;
    heap_.emplace_back(0.0, s);

    while (!heap_.empty()) {
        std::pop_heap(heap_.begin(), heap_.end(), cmp);
        double topCost = heap_.back().first;
        int cur = heap_.back().second;
        heap_.pop_back();

        if (cost_[cur] != topCost) continue;

        int x = cur % W;
        int y = cur / W;
        closed_[cur] = stamp_;

        if (x == dest.x && y == dest.y) break;

        for (int d = 0; d < 4; d++) {
            int newX = x + DX[d];
            int newY = y + DY[d];
            if (newX < 0 || newX >= W || newY < 0 || newY >= H) continue;

            int nb = idx(newX, newY);
            if (closed_[nb] == stamp_) continue;

            Edge* edge = getEdge(x, y, newX, newY);
            double costNew = cost_[cur] + calSimpleCost(edge);

            touch(nb);
            if (costNew < cost_[nb]) {
                cost_[nb] = costNew;
                parent_[nb] = cur;
                heap_.emplace_back(costNew, nb);
                std::push_heap(heap_.begin(), heap_.end(), cmp);
            }
        }
    }
}

// 移除 net 目前路徑佔用的 demand
void Router::ripUp(Net& net) {
    for (auto& e : net.edges) {
        e->demand -= 1;
        e->netIds.erase(std::remove(e->netIds.begin(), e->netIds.end(), net.id), e->netIds.end());
    }
    net.edges.clear();
    net.path.clear();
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
        ripUp(net);
        aStarScearch(net, iteration);
        tracePath(net);
    }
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
        ripUp(net);
        nonoverflowSearch(net);
        tracePath(net);
    }
}

void Router::run(Graph& graph) {
    std::cout << "[Router] Initial Routing started." << std::endl;

    std::vector<int> netOrder(graph.nets.size()); // 以HPWL排序net的ID
    std::iota(netOrder.begin(), netOrder.end(), 0);
    // std::sort(netOrder.begin(), netOrder.end(), [&](int a, int b) {
    //     return graph.nets[a].hpwl > graph.nets[b].hpwl; // Sort by HPWL descending
    // });

    for (auto& netId : netOrder) {
        Net& net = graph.nets[netId];
        aStarScearch(net);
        tracePath(net);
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
