#ifndef SHORTEST_PATH_HPP
#define SHORTEST_PATH_HPP

#include "Graph.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <tuple>
#include <vector>

// Stores shortest distances and parent information.
struct PathResult {
    std::vector<double> distances;
    std::vector<int> parents;
    bool negativeCycleDetected = false;
    std::size_t statesPopped = 0; // priority-queue pops (Dijkstra only)

    // Rebuild source -> target by following parent pointers.
    // Empty result: unreachable target or a negative cycle was found.
    std::vector<int> reconstructPath(int target) const {
        if (target < 0 || target >= static_cast<int>(distances.size())) {
            throw std::out_of_range("Invalid path vertex");
        }
        std::vector<int> path;
        if (negativeCycleDetected ||
            distances[target] == std::numeric_limits<double>::infinity()) {
            return path;
        }
        for (int curr = target; curr != -1; curr = parents[curr]) {
            path.push_back(curr);
            if (path.size() > parents.size()) {
                return {}; // corrupted parent data
            }
        }
        std::reverse(path.begin(), path.end());
        return path;
    }
};

// Stores the result and performance information for a single-pair search
// (A* or target-directed Dijkstra).
struct AStarResult {
    bool found = false;
    double distance = std::numeric_limits<double>::infinity();
    std::vector<int> path;
    std::size_t statesPopped = 0;
};

namespace ShortestPath {

// Validate a vertex index.
inline void validateVertex(const Graph& graph, int vertex) {
    if (vertex < 0 || vertex >= graph.getVertexCount()) {
        throw std::out_of_range("Invalid vertex index");
    }
}

// Negative weights are rejected as soon as Dijkstra/A* relaxes one,
// so a single query never pays for an O(E) scan of the whole graph.
inline void requireNonNegative(const Edge& edge) {
    if (edge.weight < 0) {
        throw std::invalid_argument(
            "This algorithm requires non-negative edge weights"
        );
    }
}

// --------------------------------------------------
// PATH RECONSTRUCTION
// --------------------------------------------------

inline std::vector<int> reconstructPath(
    const std::vector<int>& parents,
    int source,
    int target
) {

    if (source < 0 || target < 0 ||
        source >= static_cast<int>(parents.size()) ||
        target >= static_cast<int>(parents.size())) {

        throw std::out_of_range("Invalid path vertex");
    }

    std::vector<int> path;

    int current = target;

    // Follow parent pointers backwards.
    while (current != -1) {

        path.push_back(current);

        if (current == source) {
            break;
        }

        current = parents[current];

        // Prevent an infinite loop if parent data is invalid.
        if (path.size() > parents.size()) {
            return {};
        }
    }

    // Target is unreachable from source.
    if (path.back() != source) {
        return {};
    }

    // Reverse to obtain source-to-target order.
    std::reverse(path.begin(), path.end());

    return path;
}

// --------------------------------------------------
// 1. DIJKSTRA'S ALGORITHM  -  O((V + E) log V)
// --------------------------------------------------

inline PathResult dijkstra(const Graph& graph, int source) {

    validateVertex(graph, source);

    int n = graph.getVertexCount();

    PathResult result;
    result.distances.assign(n, std::numeric_limits<double>::infinity());
    result.parents.assign(n, -1);

    // Distance from source to itself is zero.
    result.distances[source] = 0;

    // Each entry contains {distance, vertex}.
    using Node = std::pair<double, int>;

    // Min-priority queue.
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    pq.push({0, source});

    while (!pq.empty()) {

        auto [currentDistance, u] = pq.top();
        pq.pop();
        result.statesPopped++;

        // Skip outdated entries (lazy deletion).
        if (currentDistance > result.distances[u]) {
            continue;
        }

        // Examine all neighbours of the current vertex.
        for (const Edge& edge : graph.getNeighbors(u)) {

            requireNonNegative(edge);

            int v = edge.to;
            double newDistance = currentDistance + edge.weight;

            // Relaxation.
            if (newDistance < result.distances[v]) {
                result.distances[v] = newDistance;
                result.parents[v] = u;
                pq.push({newDistance, v});
            }
        }
    }

    return result;
}

// Single-pair Dijkstra that stops as soon as the target is settled.
// This is the fair baseline for the A* comparison (Task 3).
inline AStarResult dijkstraToTarget(const Graph& graph, int source, int target) {

    validateVertex(graph, source);
    validateVertex(graph, target);

    int n = graph.getVertexCount();
    AStarResult result;

    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<int> parents(n, -1);

    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    dist[source] = 0;
    pq.push({0, source});

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        result.statesPopped++;

        if (d > dist[u]) {
            continue;
        }

        if (u == target) {
            result.found = true;
            result.distance = d;
            result.path = reconstructPath(parents, source, target);
            return result;
        }

        for (const Edge& edge : graph.getNeighbors(u)) {
            requireNonNegative(edge);
            int v = edge.to;
            double nd = d + edge.weight;
            if (nd < dist[v]) {
                dist[v] = nd;
                parents[v] = u;
                pq.push({nd, v});
            }
        }
    }

    return result;
}

// --------------------------------------------------
// 2. BELLMAN-FORD ALGORITHM  -  O(V * E)
// --------------------------------------------------

inline PathResult bellmanFord(
    const Graph& graph,
    int source
) {

    validateVertex(graph, source);

    int n = graph.getVertexCount();
    const double INF = std::numeric_limits<double>::infinity();

    PathResult result;
    result.distances.assign(n, INF);
    result.parents.assign(n, -1);
    result.distances[source] = 0;

    // Relax all edges up to V-1 times.
    for (int i = 0; i < n - 1; i++) {

        bool updated = false;

        for (int u = 0; u < n; u++) {

            // Skip unreachable vertices.
            if (result.distances[u] == INF) {
                continue;
            }

            for (const Edge& edge : graph.getNeighbors(u)) {

                int v = edge.to;
                double newDistance = result.distances[u] + edge.weight;

                // Relaxation.
                if (newDistance < result.distances[v]) {
                    result.distances[v] = newDistance;
                    result.parents[v] = u;
                    updated = true;
                }
            }
        }

        // Stop if no distances changed (early termination).
        if (!updated) {
            break;
        }
    }

    // One additional pass to detect reachable negative cycles.
    for (int u = 0; u < n; u++) {

        if (result.distances[u] == INF) {
            continue;
        }

        for (const Edge& edge : graph.getNeighbors(u)) {
            if (result.distances[u] + edge.weight < result.distances[edge.to]) {
                result.negativeCycleDetected = true;
                return result;
            }
        }
    }

    return result;
}

// --------------------------------------------------
// 3. EUCLIDEAN HEURISTIC FOR A*
// --------------------------------------------------

inline double euclideanHeuristic(
    const Graph& graph,
    int vertex,
    int target
) {

    Point p1 = graph.getCoordinates(vertex);
    Point p2 = graph.getCoordinates(target);

    double dx = p1.x - p2.x;
    double dy = p1.y - p2.y;

    return std::sqrt(dx * dx + dy * dy);
}

// --------------------------------------------------
// 4. A* SEARCH ALGORITHM
// --------------------------------------------------

inline AStarResult aStar(
    const Graph& graph,
    int source,
    int target
) {

    validateVertex(graph, source);
    validateVertex(graph, target);

    int n = graph.getVertexCount();

    AStarResult result;

    if (source == target) {
        result.found = true;
        result.distance = 0;
        result.path.push_back(source);
        return result;
    }

    std::vector<double> gScore(n, std::numeric_limits<double>::infinity());
    std::vector<int> parents(n, -1);

    // Queue entries: {fScore, gScore, vertex}.
    using Node = std::tuple<double, double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;

    gScore[source] = 0;
    pq.push({euclideanHeuristic(graph, source, target), 0, source});

    while (!pq.empty()) {

        auto [currentF, currentG, u] = pq.top();
        pq.pop();
        (void)currentF;

        // Count every popped queue state.
        result.statesPopped++;

        // Skip outdated entries.
        if (currentG > gScore[u]) {
            continue;
        }

        // Target reached.
        if (u == target) {
            result.found = true;
            result.distance = gScore[target];
            result.path = reconstructPath(parents, source, target);
            return result;
        }

        // Examine neighbours.
        for (const Edge& edge : graph.getNeighbors(u)) {

            requireNonNegative(edge);

            int v = edge.to;
            double tentativeG = gScore[u] + edge.weight;

            if (tentativeG < gScore[v]) {
                parents[v] = u;
                gScore[v] = tentativeG;
                double f = tentativeG + euclideanHeuristic(graph, v, target);
                pq.push({f, tentativeG, v});
            }
        }
    }

    // No route exists.
    return result;
}

} // namespace ShortestPath

// Class interface from the reference architecture (Section 2.2).
class ShortestPathEngine {
public:
    static PathResult dijkstra(const Graph& g, int source) {
        return ShortestPath::dijkstra(g, source);
    }
    static PathResult bellmanFord(const Graph& g, int source) {
        return ShortestPath::bellmanFord(g, source);
    }
    static AStarResult aStar(const Graph& g, int source, int target) {
        return ShortestPath::aStar(g, source, target);
    }
    static AStarResult dijkstraToTarget(const Graph& g, int source, int target) {
        return ShortestPath::dijkstraToTarget(g, source, target);
    }
};

#endif // SHORTEST_PATH_HPP
