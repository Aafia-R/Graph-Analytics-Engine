#ifndef NETWORK_OPT_HPP
#define NETWORK_OPT_HPP

#include "Graph.hpp"

#include <algorithm>
#include <limits>
#include <queue>
#include <stdexcept>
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

// ==================== Implementation ====================

// Initialize each vertex as a separate set.
inline DisjointSetUnion::DisjointSetUnion(int n) : components(n) {
    if (n < 0) {
        throw std::invalid_argument("Negative DSU size.");
    }
    parent.resize(n);
    rank.resize(n, 0);

    for (int i = 0; i < n; i++) {
        parent[i] = i;
    }
}

// Find the root of a set using path compression.
inline int DisjointSetUnion::find(int x) {
    if (x < 0 || x >= static_cast<int>(parent.size())) {
        throw std::out_of_range("Invalid DSU index.");
    }

    if (parent[x] != x) {
        parent[x] = find(parent[x]);
    }
    return parent[x];
}

// Merge two sets using union by rank.
inline bool DisjointSetUnion::unite(int x, int y) {
    int rootX = find(x);
    int rootY = find(y);

    if (rootX == rootY) {
        return false;
    }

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

inline int DisjointSetUnion::getComponentCount() const {
    return components;
}

inline bool WeightedEdge::operator<(const WeightedEdge& other) const {
    return weight < other.weight;
}

// Kruskal's minimum spanning tree.
inline MSTResult NetworkOptimizer::computeKruskalMST(const Graph& g) {
    if (g.isDirected()) {
        throw std::logic_error("Kruskal's MST requires an undirected graph.");
    }

    int V = g.getNumVertices();
    std::vector<WeightedEdge> allEdges;

    // Collect each undirected edge once and skip self-loops.
    for (int u = 0; u < V; u++) {
        for (const Edge& edge : g.getNeighbors(u)) {
            if (u < edge.to) {
                allEdges.push_back({u, edge.to, edge.weight});
            }
        }
    }

    // Process edges from lowest to highest weight.
    std::sort(allEdges.begin(), allEdges.end());

    DisjointSetUnion dsu(V);
    MSTResult result;

    for (const WeightedEdge& edge : allEdges) {
        // Unite returns false if this edge would form a cycle.
        if (dsu.unite(edge.u, edge.v)) {
            result.mstEdges.push_back(edge);
            result.totalCost += edge.weight;

            if (static_cast<int>(result.mstEdges.size()) == V - 1) {
                break;
            }
        }
    }

    // For disconnected graphs, the selected edges form a spanning forest.
    result.isConnected = (dsu.getComponentCount() == 1);
    return result;
}

// Edmonds-Karp maximum flow and minimum cut.
inline MaxFlowResult NetworkOptimizer::computeEdmondsKarp(
    const Graph& g, int source, int sink) {

    g.validateVertex(source);
    g.validateVertex(sink);

    MaxFlowResult result;
    if (source == sink) {
        return result;
    }

    int V = g.getNumVertices();

    struct ResidualEdge {
        int to;
        int reverseIndex;
        long long capacity;
    };

    std::vector<std::vector<ResidualEdge>> residual(V);

    // Build the residual graph using forward and reverse edges.
    for (int u = 0; u < V; u++) {
        for (const Edge& edge : g.getNeighbors(u)) {
            int v = edge.to;

            if (edge.capacity < 0) {
                throw std::invalid_argument("Negative edge capacity.");
            }
            if (u == v || edge.capacity == 0) {
                continue;
            }

            int forwardIndex = static_cast<int>(residual[u].size());
            int reverseIndex = static_cast<int>(residual[v].size());

            residual[u].push_back({v, reverseIndex, edge.capacity});
            residual[v].push_back({u, forwardIndex, 0});
        }
    }

    std::vector<int> parent(V);
    std::vector<int> parentEdge(V);

    while (true) {
        std::fill(parent.begin(), parent.end(), -1);
        std::fill(parentEdge.begin(), parentEdge.end(), -1);

        // BFS to find an augmenting path from source to sink.
        std::queue<int> q;
        q.push(source);
        parent[source] = source;

        while (!q.empty() && parent[sink] == -1) {
            int u = q.front();
            q.pop();

            for (int i = 0; i < static_cast<int>(residual[u].size()); i++) {
                int v = residual[u][i].to;

                if (parent[v] == -1 && residual[u][i].capacity > 0) {
                    parent[v] = u;
                    parentEdge[v] = i;
                    q.push(v);

                    if (v == sink) {
                        break;
                    }
                }
            }
        }

        // Stop when there is no remaining augmenting path.
        if (parent[sink] == -1) {
            break;
        }

        // Find the bottleneck capacity along the path.
        long long pathFlow = std::numeric_limits<long long>::max();

        for (int v = sink; v != source; v = parent[v]) {
            int u = parent[v];
            int i = parentEdge[v];
            pathFlow = std::min(pathFlow, residual[u][i].capacity);
        }

        // Update forward and reverse capacities.
        for (int v = sink; v != source; v = parent[v]) {
            int u = parent[v];
            int i = parentEdge[v];
            int reverseIndex = residual[u][i].reverseIndex;

            residual[u][i].capacity -= pathFlow;
            residual[v][reverseIndex].capacity += pathFlow;
        }

        result.maxFlow += pathFlow;
    }

    // The last unsuccessful BFS identifies every reachable vertex.
    // Original positive-capacity edges from reachable to unreachable
    // vertices form the minimum cut.
    for (int u = 0; u < V; u++) {
        if (parent[u] == -1) {
            continue;
        }

        for (const Edge& edge : g.getNeighbors(u)) {
            if (parent[edge.to] == -1 && edge.capacity > 0) {
                result.minCutEdges.push_back({u, edge.to, edge.capacity});
            }
        }
    }

    return result;
}

#endif // NETWORK_OPT_HPP
