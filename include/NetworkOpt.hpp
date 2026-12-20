#ifndef NETWORK_OPT_HPP
#define NETWORK_OPT_HPP

#include "Graphs.hpp"
#include <vector>

class DisjointSetUnion {
private:
    std::vector<int> parent;
    std::vector<int> rank;
    int components;

public:
    explicit DisjointSetUnion(int n);
    int find(int x);
    bool unite(int x, int y);
    int getComponentCount() const;
};

struct WeightedEdge {
    int u, v;
    double weight;

    bool operator<(const WeightedEdge& other) const;
};

struct MSTResult {
    double totalCost = 0.0;
    std::vector<WeightedEdge> mstEdges;
    bool isConnected = false;
};

struct CutEdge {
    int u, v;
    int capacity;
};

struct MaxFlowResult {
    long long maxFlow = 0;
    std::vector<CutEdge> minCutEdges;
};

class NetworkOptimizer {
public:
    static MSTResult computeKruskalMST(const Graph& g);
    static MaxFlowResult computeEdmondsKarp(const Graph& g, int source, int sink);
};

#endif
