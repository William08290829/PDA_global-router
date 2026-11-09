#pragma once
#include "../Structure/Structure.hpp"
#include "../Timer/Timer.hpp"
#include <vector>
#include <iostream>
#include <limits>
#include <queue>
#include <unordered_set>
#include <cstdint>
#include <climits>
#include <cmath>
#include <algorithm>
#include <random>
#include <numeric>

class Router {
public:
    Router(Graph& g, uint32_t seed = 124);
    void run(Graph& graph);
    int getTotalOverflow(const Graph& graph);

private:
    Graph& graph_;
    std::mt19937 rng_;

    // ---- 所有 net 共用的搜尋緩衝區（大小 = width * height，以 y * width + x 為索引）----
    // 取代以前每個 net 都重新配置的 cellGraph / visited 與逐格 new/delete。
    // 用 stamp（搜尋編號）判斷資料是否屬於本次搜尋，不必每次清空整個陣列。
    std::vector<double> gCost_;    // 起點 -> 該格的實際成本
    std::vector<double> cost_;     // A*: g + h；Refinement: 累計成本
    std::vector<int>    parent_;   // 來源格的索引，-1 表示沒有
    std::vector<int>    touched_;  // touched_[i] == stamp_ 表示本次搜尋碰過這格
    std::vector<int>    closed_;   // closed_[i] == stamp_ 表示本次搜尋已展開（原本的 visited）
    int stamp_ = 0;

    // open list 的底層儲存，重複使用以免每個 net 重新配置
    std::vector<std::pair<double, int>> heap_;
    // tracePath 用的暫存
    std::vector<int> pathBuf_;

    struct PairCompare {
        // 只比較 cost，與原本 priority_queue 的比較方式完全相同（保證輸出一致）
        bool operator()(const std::pair<double, int>& a,
                        const std::pair<double, int>& b) const {
            return a.first > b.first; // min-heap
        }
    };

    int  idx(int x, int y) const { return y * graph_.width + x; }
    void newSearch();
    void touch(int i);

    Edge* getEdge(int x1, int y1, int x2, int y2);
    double calEdgeCost(Edge* edge, int iteration);
    void aStarScearch(Net& net, int iteration = 0);
    void nonoverflowSearch(Net& net);
    void tracePath(Net& net);
    void ripUp(Net& net);
    void MainStage(int iteration = 0);
    void RefinementStage();
};
