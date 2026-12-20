#ifndef NETWORK_OPT_HPP
#define NETWORK_OPT_HPP

#include "Graphs.hpp"
#include <algorithm>
#include <cstddef>
#include <limits>
#include <numeric>
#include <queue>
#include <vector>
using namespace std;

class DisjointSetUnion {
private:
    std::vector<int> parent;
    std::vector<int> rank;
    int components;

public:
    explicit DisjointSetUnion(int n) : parent(n), rank(n, 0), components(n) {
        std::iota(parent.begin(), parent.end(), 0);
    }

    int find(int x) {
        if (parent[x] != x) {
            parent[x] = find(parent[x]); // Path compression
        }
        return parent[x];
    }

    bool unite(int x, int y) {
        int rootX = find(x);
        int rootY = find(y);
        if (rootX == rootY) return false;

        // Union by rank
        if (rank[rootX] < rank[rootY]) {
            parent[rootX] = rootY;
        } else if (rank[rootX] > rank[rootY]) {
            parent[rootY] = rootX;
        } else {
            parent[rootY] = rootX;
            rank[rootX]++;
        }
        components--;
        return true;
    }

    int getComponentCount() const { return components; }
};

struct WeightedEdge {
    int u, v;
    double weight;
    bool operator<(const WeightedEdge& other) const {
        return weight < other.weight;
    }
};

struct MSTResult {
    double totalCost = 0.0;
    std::vector<WeightedEdge> mstEdges;
    bool isConnected = false;
};

struct CutEdge {
    int u;
    int v;
    int capacity;
};

struct MaxFlowResult {
    long long maxFlow = 0;
    vector<CutEdge> minCutEdges;
};

class NetworkOptimizer {
public:
    // Kruskal's Algorithm: O(E log E)
    static MSTResult computeKruskalMST(const Graph& g) {
        if (g.isDirected()) {
            throw std::logic_error("Kruskal's MST requires an undirected graph.");
        }
        int V = g.getNumVertices();
        std::vector<WeightedEdge> allEdges;

        for (int u = 0; u < V; ++u) {
            for (const auto& edge : g.getNeighbors(u)) {
                if (u < edge.to) { // Avoid duplicate undirected edges
                    allEdges.push_back({u, edge.to, edge.weight});
                }
            }
        }

        std::sort(allEdges.begin(), allEdges.end());
        DisjointSetUnion dsu(V);
        MSTResult result;

        for (const auto& edge : allEdges) {
            if (dsu.unite(edge.u, edge.v)) {
                result.mstEdges.push_back(edge);
                result.totalCost += edge.weight;
                if (static_cast<int>(result.mstEdges.size()) == V - 1) break;
            }
        }

        result.isConnected = (dsu.getComponentCount() == 1);

        return result;
    }

    static MaxFlowResult computeEdmondsKarp(const Graph& g, int source, int sink) {
        g.validateVertex(source);
        g.validateVertex(sink);

        MaxFlowResult result;
        if (source == sink) {
            return result;
        }

        struct FlowEdge {
            int to;
            size_t rev;
            int cap;
            int originalCap;
        };

        const int V = g.getNumVertices();
        vector<vector<FlowEdge>> residual(V);
        auto addResidualEdge = [&](int u, int v, int cap) {
            std::size_t fwdIdx = residual[u].size();
            std::size_t bwdIdx = residual[v].size();
            residual[u].push_back({v, bwdIdx, cap, cap});
            residual[v].push_back({u, fwdIdx, 0, 0});
        };

        for (int u = 0; u < V; ++u) {
            for (const auto& edge : g.getNeighbors(u)) {
                if (u != edge.to && edge.capacity > 0) {
                    addResidualEdge(u, edge.to, edge.capacity);
                }
            }
        }

        vector<int> parentNode(V, -1);
        vector<size_t> parentEdge(V, 0);
        auto bfs = [&]() -> int {
            std::fill(parentNode.begin(), parentNode.end(), -1);
            parentNode[source] = source;

            queue<pair<int, int>> q;
            q.push({source, numeric_limits<int>::max()});

            while (!q.empty()) {
                auto [u, flowSoFar] = q.front();
                q.pop();

                for (std::size_t i = 0; i < residual[u].size(); ++i) {
                    const auto& e = residual[u][i];
                    if (parentNode[e.to] == -1 && e.cap > 0) {
                        parentNode[e.to] = u;
                        parentEdge[e.to] = i;
                        int nextFlow = std::min(flowSoFar, e.cap);
                        if (e.to == sink) {
                            return nextFlow;
                        }
                        q.push({e.to, nextFlow});
                    }
                }
            }
            return 0;
        };

        while (int pushed = bfs()) {
            result.maxFlow += pushed;
            for (int curr = sink; curr != source; curr = parentNode[curr]) {
                int prev = parentNode[curr];
                size_t idx = parentEdge[curr];
                residual[prev][idx].cap -= pushed;
                size_t revIdx = residual[prev][idx].rev;
                residual[curr][revIdx].cap += pushed;
            }
        }

        vector<bool> reachable(V, false);
        queue<int> q;
        reachable[source] = true;
        q.push(source);

        while (!q.empty()) {
            int u = q.front();
            q.pop();
            for (const auto& e : residual[u]) {
                if (!reachable[e.to] && e.cap > 0) {
                    reachable[e.to] = true;
                    q.push(e.to);
                }
            }
        }

        for (int u = 0; u < V; ++u) {
            if (!reachable[u]) {
                continue;
            }
            for (const auto& e : residual[u]) {
                if (e.originalCap > 0 && !reachable[e.to]) {
                    result.minCutEdges.push_back({u, e.to, e.originalCap});
                }
            }
        }

        return result;
    }
};

#endif // NETWORK_OPT_HPP
