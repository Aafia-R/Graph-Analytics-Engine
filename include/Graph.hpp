#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <fstream>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

struct Edge {
    int to;
    double weight=1.0;
    int capacity;

    Edge(int t = -1, double w = 1.0, int cap = 0)
        : to(t), weight(w), capacity(cap) {}
};

struct Point {
    double x;
    double y;

    Point(double px = 0.0, double py = 0.0) : x(px), y(py) {}
};

class Graph {
private:
    int numVertices;
    bool directed;
    std::vector<std::vector<Edge>> adjList;
    std::vector<Point> coords;

public:
    explicit Graph(int vertices, bool isDirected = false)
        : numVertices(vertices),
          directed(isDirected),
          adjList(vertices),
          coords(vertices) {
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

#endif // GRAPH_HPP
