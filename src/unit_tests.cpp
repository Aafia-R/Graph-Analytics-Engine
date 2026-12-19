
#include "../include/Graph.hpp"
#include "../include/ShortestPath.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

using namespace ShortestPath;

bool approximatelyEqual(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

// --------------------------------------------------
// TEST 1: DIJKSTRA
// --------------------------------------------------

void testDijkstra() {
    Graph graph(5, true);

    graph.addEdge(0, 1, 4);
    graph.addEdge(0, 2, 1);
    graph.addEdge(2, 1, 2);
    graph.addEdge(1, 3, 1);
    graph.addEdge(2, 3, 5);

    PathResult result = dijkstra(graph, 0);

    assert(approximatelyEqual(result.distances[0], 0));
    assert(approximatelyEqual(result.distances[1], 3));
    assert(approximatelyEqual(result.distances[2], 1));
    assert(approximatelyEqual(result.distances[3], 4));

    assert(std::isinf(result.distances[4]));

    std::cout << "Dijkstra test passed\n";
}

// --------------------------------------------------
// TEST 2: BELLMAN-FORD WITH NEGATIVE EDGE
// --------------------------------------------------

void testBellmanFord() {
    Graph graph(5, true);

    graph.addEdge(0, 1, 4);
    graph.addEdge(0, 2, 5);
    graph.addEdge(1, 2, -2);
    graph.addEdge(2, 3, 3);
    graph.addEdge(1, 3, 6);

    PathResult result = bellmanFord(graph, 0);

    assert(!result.negativeCycleDetected);

    assert(approximatelyEqual(result.distances[0], 0));
    assert(approximatelyEqual(result.distances[1], 4));
    assert(approximatelyEqual(result.distances[2], 2));
    assert(approximatelyEqual(result.distances[3], 5));

    std::cout << "Bellman-Ford test passed\n";
}

// --------------------------------------------------
// TEST 3: NEGATIVE CYCLE DETECTION
// --------------------------------------------------

void testNegativeCycle() {
    Graph graph(4, true);

    graph.addEdge(0, 1, 1);
    graph.addEdge(1, 2, -2);
    graph.addEdge(2, 1, -2);
    graph.addEdge(2, 3, 4);

    PathResult result = bellmanFord(graph, 0);

    assert(result.negativeCycleDetected);

    std::cout << "Negative-cycle test passed\n";
}

// --------------------------------------------------
// TEST 4: PATH RECONSTRUCTION
// --------------------------------------------------

void testPathReconstruction() {
    std::vector<int> parents = {-1, 0, 1, 2, -1};

    std::vector<int> path =
        reconstructPath(parents, 0, 3);

    std::vector<int> expected = {0, 1, 2, 3};

    assert(path == expected);

    // Vertex 4 is unreachable from vertex 0.
    std::vector<int> unreachablePath =
        reconstructPath(parents, 0, 4);

    assert(unreachablePath.empty());

    std::cout << "Path reconstruction test passed\n";
}

// --------------------------------------------------
// TEST 5: A* SEARCH
// --------------------------------------------------

void testAStar() {
    Graph graph(4, true);

    graph.setCoordinates(0, 0, 0);
    graph.setCoordinates(1, 1, 0);
    graph.setCoordinates(2, 0, 1);
    graph.setCoordinates(3, 1, 1);

    graph.addEdge(0, 1, 1);
    graph.addEdge(0, 2, 1);
    graph.addEdge(1, 3, 1);
    graph.addEdge(2, 3, 1);

    AStarResult result = aStar(graph, 0, 3);

    assert(result.found);
    assert(approximatelyEqual(result.distance, 2));
    assert(!result.path.empty());
    assert(result.path.front() == 0);
    assert(result.path.back() == 3);
    assert(result.statesPopped > 0);

    std::cout << "A* test passed\n";
}

// --------------------------------------------------
// TEST 6: SOURCE AND TARGET ARE THE SAME
// --------------------------------------------------

void testSameSourceAndTarget() {
    Graph graph(2, true);

    graph.addEdge(0, 1, 5);

    AStarResult result = aStar(graph, 0, 0);

    assert(result.found);
    assert(approximatelyEqual(result.distance, 0));
    assert(result.path.size() == 1);
    assert(result.path[0] == 0);

    std::cout << "Same-source-target test passed\n";
}

// --------------------------------------------------
// MAIN TEST RUNNER
// --------------------------------------------------

int main() {
    testDijkstra();
    testBellmanFord();
    testNegativeCycle();
    testPathReconstruction();
    testAStar();
    testSameSourceAndTarget();

    std::cout << "\nAll shortest path tests passed!\n";

    return 0;
}
