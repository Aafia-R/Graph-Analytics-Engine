#include <cassert>
#include <iostream>
#include "../include/Graphs.hpp"
#include "../include/NetworkOpt.hpp"

int main() {
    Graph isb(4, true); // 0: Faizabad, 1: G-9, 2: F-10, 3: Blue Area
    isb.addEdge(0, 1, 1.0, 10);
    isb.addEdge(0, 2, 1.0, 10);
    isb.addEdge(1, 2, 1.0, 1);
    isb.addEdge(1, 3, 1.0, 10);
    isb.addEdge(2, 3, 1.0, 10);
    
    auto res = NetworkOptimizer::computeEdmondsKarp(isb, 0, 3);
    assert(res.maxFlow == 20);

    long long cutSum = 0;
    for (const auto& edge : res.minCutEdges) {
        cutSum += edge.capacity;
    }
    assert(cutSum == res.maxFlow);
    assert(res.minCutEdges.size() == 2);

    std::cout << "Passed! Max flow = " << res.maxFlow << "\n";
    return 0;
}
