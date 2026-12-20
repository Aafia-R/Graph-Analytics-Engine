#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

struct Edge {
    int to;
    double weight = 1.0;
    int capacity; // used by Edmonds-Karp (Module C)

    Edge(int t = -1, double w = 1.0, int cap = 0)
        : to(t), weight(w), capacity(cap) {}
};

// 2D position of a vertex, used by the A* Euclidean heuristic.
struct Point {
    double x;
    double y;

    Point(double px = 0.0, double py = 0.0) : x(px), y(py) {}
};

// Dense representation produced by Graph::toAdjacencyMatrix().
// weight[u][v] is the cheapest u->v edge (infinity if there is none,
// 0 on the diagonal); capacity[u][v] is the summed capacity of u->v edges.
struct AdjacencyMatrix {
    std::vector<std::vector<double>> weight;
    std::vector<std::vector<int>> capacity;
};

class Graph {
private:
    int numVertices;
    bool directed;
    std::size_t numEdges = 0; // logical edges (an undirected edge counts once)
    std::vector<std::vector<Edge>> adjList;
    std::vector<Point> coords;

public:
    // Largest V we allow for the O(V^2) matrix conversion (~3 GB guard).
    static constexpr int MAX_MATRIX_VERTICES = 20000;

    explicit Graph(int vertices, bool isDirected = false)
        : numVertices(vertices),
          directed(isDirected),
          adjList(vertices > 0 ? vertices : 0),
          coords(vertices > 0 ? vertices : 0) {
        ////reject zero or negative vertex counts right away
        if (vertices <= 0) {
            throw std::invalid_argument("Number of vertices must be positive.");
        }
    }

    int getVertexCount() const {
        ////return total number of vertices
        return numVertices;
    }

    ////kept as an alias in case another file calls getNumVertices()
    int getNumVertices() const {
        return numVertices;
    }

    std::size_t getNumEdges() const {
        return numEdges;
    }

    bool isDirected() const {
        ////tell callers whether edges are one-way or two-way
        return directed;
    }

    void validateVertex(int v) const {
        ////stop out-of-range indices before array access
        if (v < 0 || v >= numVertices) {
            throw std::out_of_range("Vertex index out of bounds: " + std::to_string(v));
        }
    }

    void addEdge(int from, int to, double weight = 1.0, int capacity = 0) {
        validateVertex(from);
        validateVertex(to);

        ////add forward edge
        adjList[from].emplace_back(to, weight, capacity);

        ////for undirected graphs, mirror the edge unless it is a self-loop
        if (!directed && from != to) {
            adjList[to].emplace_back(from, weight, capacity);
        }
        ++numEdges;
    }

    const std::vector<Edge>& getNeighbors(int vertex) const {
        validateVertex(vertex);
        return adjList[vertex];
    }

    void setCoordinates(int vertex, double x, double y) {
        validateVertex(vertex);
        coords[vertex] = Point(x, y);
    }

    Point getCoordinates(int vertex) const {
        validateVertex(vertex);
        return coords[vertex];
    }

    ////a graph is "dense" when E > V^2 / 4 (assignment definition)
    bool isDense() const {
        const double v = static_cast<double>(numVertices);
        return static_cast<double>(numEdges) > (v * v) / 4.0;
    }

    ////optional O(V^2) conversion for dense graphs; the adjacency list stays
    ////the default representation because it needs only O(V + E) space
    AdjacencyMatrix toAdjacencyMatrix() const {
        if (numVertices > MAX_MATRIX_VERTICES) {
            throw std::length_error(
                "Graph too large for an adjacency matrix (V > " +
                std::to_string(MAX_MATRIX_VERTICES) + ").");
        }

        const double INF = std::numeric_limits<double>::infinity();
        const std::size_t n = static_cast<std::size_t>(numVertices);

        AdjacencyMatrix m;
        m.weight.assign(n, std::vector<double>(n, INF));
        m.capacity.assign(n, std::vector<int>(n, 0));

        for (std::size_t i = 0; i < n; ++i) {
            m.weight[i][i] = 0.0;
        }

        for (int u = 0; u < numVertices; ++u) {
            for (const Edge& e : adjList[u]) {
                double& w = m.weight[u][e.to];
                if (u != e.to) {
                    w = std::min(w, e.weight);
                }
                m.capacity[u][e.to] += e.capacity;
            }
        }
        return m;
    }

    // Load graph from standardized edge-list file:
    // First line: <V> <E> <isDirected (0/1)>
    // Next E lines: <u> <v> <weight> <capacity>
    static Graph loadFromFile(const std::string& filename) {
        std::ifstream infile(filename);
        if (!infile.is_open()) {
            throw std::runtime_error("Failed to open graph file: " + filename);
        }

        int V = 0;
        int E = 0;
        int dirFlag = 0;
        if (!(infile >> V >> E >> dirFlag)) {
            throw std::runtime_error("Invalid graph header in file: " + filename);
        }
        if (E < 0) {
            throw std::runtime_error("Negative edge count in file: " + filename);
        }

        Graph g(V, dirFlag == 1);

        for (int i = 0; i < E; ++i) {
            int u = 0;
            int v = 0;
            int cap = 0;
            double w = 0.0;
            if (!(infile >> u >> v >> w >> cap)) {
                throw std::runtime_error("Malformed edge at line " + std::to_string(i + 2));
            }
            g.addEdge(u, v, w, cap);
        }

        return g;
    }

    std::pair<std::vector<int>, bool> bfsAndBipartiteCheck(int startNode) const {
        validateVertex(startNode);

        ////-1 means not visited yet
        std::vector<int> dist(numVertices, -1);
        std::vector<int> color(numVertices, -1);
        bool isBipartite = true;

        std::queue<int> q;
        dist[startNode] = 0;
        color[startNode] = 0;
        q.push(startNode);

        while (!q.empty()) {
            int u = q.front();
            q.pop();

            for (const auto& edge : adjList[u]) {
                int v = edge.to;
                if (dist[v] == -1) {
                    ////first time seeing v: record hop count and opposite color
                    dist[v] = dist[u] + 1;
                    color[v] = 1 - color[u];
                    q.push(v);
                } else if (color[v] == color[u]) {
                    ////same color on both ends means an odd cycle exists
                    isBipartite = false;
                }
            }
        }

        return {dist, isBipartite};
    }
};

// --------------------------------------------------
// Deterministic graph generators (std::mt19937, fixed seed)
// --------------------------------------------------
namespace GraphGenerator {

// Random graph with exactly E edges (self-loops are re-drawn).
inline Graph randomGraph(int V, int E, bool directed, double maxWeight = 100.0,
                         unsigned int seed = 42) {
    if (V < 2 && E > 0) {
        throw std::invalid_argument("Need at least 2 vertices to place edges.");
    }
    Graph g(V, directed);
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> vertDist(0, V - 1);
    std::uniform_real_distribution<double> weightDist(1.0, maxWeight);
    std::uniform_int_distribution<int> capDist(10, 100);

    int added = 0;
    while (added < E) {
        int u = vertDist(rng);
        int v = vertDist(rng);
        if (u == v) {
            continue;
        }
        g.addEdge(u, v, weightDist(rng), capDist(rng));
        ++added;
    }
    return g;
}

// Random directed acyclic graph: every edge goes from a lower to a higher index.
inline Graph randomDAG(int V, int E, unsigned int seed = 42) {
    if (V < 2 && E > 0) {
        throw std::invalid_argument("Need at least 2 vertices to place edges.");
    }
    Graph g(V, true);
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> vertDist(0, V - 1);
    std::uniform_real_distribution<double> weightDist(1.0, 100.0);

    int added = 0;
    while (added < E) {
        int u = vertDist(rng);
        int v = vertDist(rng);
        if (u == v) {
            continue;
        }
        if (u > v) {
            std::swap(u, v);
        }
        g.addEdge(u, v, weightDist(rng), 1);
        ++added;
    }
    return g;
}

// Road-network-like graph for A*: vertices sit on a jittered sqrt(V) x sqrt(V)
// grid and connect to nearby cells. Edge weight = Euclidean length * factor
// in [1, 1.3], so the straight-line distance never overestimates (admissible).
inline Graph geometricGraph(int V, unsigned int seed = 42) {
    Graph g(V, false);
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> jitter(-0.3, 0.3);
    std::uniform_real_distribution<double> factor(1.0, 1.3);
    std::uniform_real_distribution<double> coin(0.0, 1.0);

    const int side = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(V))));
    for (int i = 0; i < V; ++i) {
        g.setCoordinates(i, (i % side) + jitter(rng), (i / side) + jitter(rng));
    }

    auto link = [&](int a, int b) {
        Point p = g.getCoordinates(a);
        Point q = g.getCoordinates(b);
        double len = std::hypot(p.x - q.x, p.y - q.y);
        g.addEdge(a, b, len * factor(rng), 50);
    };

    for (int i = 0; i < V; ++i) {
        int c = i % side;
        if (c + 1 < side && i + 1 < V) link(i, i + 1);          // right
        if (i + side < V) link(i, i + side);                   // down
        if (c + 1 < side && i + side + 1 < V && coin(rng) < 0.3) {
            link(i, i + side + 1);                             // diagonal shortcut
        }
    }
    return g;
}

} // namespace GraphGenerator

#endif // GRAPH_HPP
