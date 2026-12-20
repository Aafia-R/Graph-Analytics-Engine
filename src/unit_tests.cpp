// ==================== unit_tests.cpp ====================
// Edge-case coverage for every module: cycles, disconnected graphs,
// empty/edgeless graphs, invalid input, and large inputs.
// Uses its own CHECK macro so tests still run when NDEBUG is defined.

#include "../include/DagAnalytics.hpp"
#include "../include/Graph.hpp"
#include "../include/NetworkOpt.hpp"
#include "../include/ShortestPath.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ShortestPath;

static int g_checks = 0;
static int g_failures = 0;

#define CHECK(cond)                                                             \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            ++g_failures;                                                       \
            std::cerr << "  FAILED: " #cond " (" << __FILE__ << ":" << __LINE__ \
                      << ")\n";                                                 \
        }                                                                       \
    } while (0)

template <typename Ex>
static bool throwsType(const std::function<void()>& fn) {
    try {
        fn();
    } catch (const Ex&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

static bool approximatelyEqual(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

static void runTest(const char* name, const std::function<void()>& test) {
    int before = g_failures;
    try {
        test();
    } catch (const std::exception& ex) {
        ++g_failures;
        std::cerr << "  EXCEPTION: " << ex.what() << "\n";
    }
    std::cout << (g_failures == before ? "PASS  " : "FAIL  ") << name << "\n";
}

// Check whether a topological ordering is valid
static bool validTopologicalOrder(const Graph& g, const std::vector<int>& order) {
    int V = g.getNumVertices();
    if (static_cast<int>(order.size()) != V) return false;

    std::vector<int> position(V, -1);
    for (int i = 0; i < V; i++) {
        int v = order[i];
        if (v < 0 || v >= V || position[v] != -1) return false;
        position[v] = i;
    }
    for (int u = 0; u < V; u++) {
        for (const auto& edge : g.getNeighbors(u)) {
            if (position[u] >= position[edge.to]) return false;
        }
    }
    return true;
}

// ==================== Module A: Graph ====================

static void testGraphConstruction() {
    CHECK(throwsType<std::invalid_argument>([] { Graph g(0); }));
    CHECK(throwsType<std::invalid_argument>([] { Graph g(-3); }));

    Graph g(3, false);
    CHECK(g.getNumVertices() == 3);
    CHECK(g.getNumEdges() == 0);
    CHECK(!g.isDirected());

    g.addEdge(0, 1, 2.5, 7);
    CHECK(g.getNumEdges() == 1);
    CHECK(g.getNeighbors(0).size() == 1);
    CHECK(g.getNeighbors(1).size() == 1); // mirrored
    CHECK(approximatelyEqual(g.getNeighbors(1)[0].weight, 2.5));
    CHECK(g.getNeighbors(1)[0].capacity == 7);

    g.addEdge(2, 2); // self-loop stored once
    CHECK(g.getNeighbors(2).size() == 1);

    CHECK(throwsType<std::out_of_range>([&] { g.addEdge(0, 3); }));
    CHECK(throwsType<std::out_of_range>([&] { g.addEdge(-1, 0); }));
    CHECK(throwsType<std::out_of_range>([&] { (void)g.getNeighbors(5); }));

    Graph d(2, true);
    d.addEdge(0, 1);
    CHECK(d.getNeighbors(0).size() == 1);
    CHECK(d.getNeighbors(1).empty()); // not mirrored
}

static void testBfsAndBipartite() {
    Graph even(4, false); // 4-cycle -> bipartite
    even.addEdge(0, 1);
    even.addEdge(1, 2);
    even.addEdge(2, 3);
    even.addEdge(3, 0);
    auto [dist, bip] = even.bfsAndBipartiteCheck(0);
    CHECK(bip);
    CHECK(dist[0] == 0 && dist[1] == 1 && dist[2] == 2 && dist[3] == 1);

    Graph odd(3, false); // triangle -> not bipartite
    odd.addEdge(0, 1);
    odd.addEdge(1, 2);
    odd.addEdge(2, 0);
    CHECK(!odd.bfsAndBipartiteCheck(0).second);

    Graph disconnected(4, false);
    disconnected.addEdge(0, 1);
    auto res = disconnected.bfsAndBipartiteCheck(0);
    CHECK(res.first[2] == -1 && res.first[3] == -1);

    Graph single(1);
    auto one = single.bfsAndBipartiteCheck(0);
    CHECK(one.first[0] == 0 && one.second);

    CHECK(throwsType<std::out_of_range>([&] { (void)single.bfsAndBipartiteCheck(1); }));
}

static void testAdjacencyMatrix() {
    Graph g(3, true);
    g.addEdge(0, 1, 5.0, 10);
    g.addEdge(0, 1, 2.0, 4); // parallel edge: keep min weight, sum capacity
    g.addEdge(1, 2, 1.0, 3);

    AdjacencyMatrix m = g.toAdjacencyMatrix();
    CHECK(approximatelyEqual(m.weight[0][1], 2.0));
    CHECK(m.capacity[0][1] == 14);
    CHECK(approximatelyEqual(m.weight[0][0], 0.0));
    CHECK(std::isinf(m.weight[2][0]));
    CHECK(std::isinf(m.weight[1][0])); // directed

    Graph dense(4, false); // complete graph K4: E = 6 > 16/4
    for (int u = 0; u < 4; ++u)
        for (int v = u + 1; v < 4; ++v) dense.addEdge(u, v);
    CHECK(dense.isDense());

    Graph sparse(100, false);
    sparse.addEdge(0, 1);
    CHECK(!sparse.isDense());

    Graph huge(Graph::MAX_MATRIX_VERTICES + 1);
    CHECK(throwsType<std::length_error>([&] { (void)huge.toAdjacencyMatrix(); }));
}

static void testLoadFromFile() {
    const std::string path = "unit_test_tmp_graph.txt";
    {
        std::ofstream out(path);
        out << "4 3 1\n0 1 2.5 10\n1 2 1.0 5\n2 3 4.0 8\n";
    }
    Graph g = Graph::loadFromFile(path);
    CHECK(g.getNumVertices() == 4);
    CHECK(g.getNumEdges() == 3);
    CHECK(g.isDirected());
    CHECK(approximatelyEqual(g.getNeighbors(0)[0].weight, 2.5));
    CHECK(g.getNeighbors(2)[0].capacity == 8);

    {
        std::ofstream out(path); // header promises 3 edges but only 2 exist
        out << "4 3 0\n0 1 2.5 10\n1 2 1.0 5\n";
    }
    CHECK(throwsType<std::runtime_error>([&] { (void)Graph::loadFromFile(path); }));

    {
        std::ofstream out(path); // vertex out of range
        out << "2 1 0\n0 5 1.0 1\n";
    }
    CHECK(throwsType<std::out_of_range>([&] { (void)Graph::loadFromFile(path); }));

    {
        std::ofstream out(path); // empty file
    }
    CHECK(throwsType<std::runtime_error>([&] { (void)Graph::loadFromFile(path); }));

    std::remove(path.c_str());
    CHECK(throwsType<std::runtime_error>([] { (void)Graph::loadFromFile("does_not_exist.txt"); }));
}

static void testCityTransitDataset() {
    // Works when run from the project root (make test does this).
    std::ifstream probe("data/city_transit.txt");
    if (!probe) {
        std::cout << "      (data/city_transit.txt not found from this directory - skipped)\n";
        return;
    }
    Graph g = Graph::loadFromFile("data/city_transit.txt");
    CHECK(g.getNumVertices() == 50);
    CHECK(!g.isDirected());
    auto mst = NetworkOptimizer::computeKruskalMST(g);
    CHECK(mst.isConnected);
    CHECK(mst.mstEdges.size() == 49);
}

static void testGenerators() {
    Graph a = GraphGenerator::randomGraph(500, 1500, false, 50.0, 1);
    Graph b = GraphGenerator::randomGraph(500, 1500, false, 50.0, 1);
    CHECK(a.getNumEdges() == 1500);
    bool same = true; // same seed -> identical graph
    for (int u = 0; u < 500 && same; ++u) {
        const auto& ea = a.getNeighbors(u);
        const auto& eb = b.getNeighbors(u);
        same = ea.size() == eb.size();
        for (std::size_t i = 0; same && i < ea.size(); ++i) {
            same = ea[i].to == eb[i].to && ea[i].weight == eb[i].weight;
        }
    }
    CHECK(same);

    Graph dag = GraphGenerator::randomDAG(300, 900);
    CHECK(validTopologicalOrder(dag, DagAnalytics::topologicalSort(dag)));
}

// ==================== Module B: shortest paths ====================

static void testDijkstra() {
    Graph graph(5, true);
    graph.addEdge(0, 1, 4);
    graph.addEdge(0, 2, 1);
    graph.addEdge(2, 1, 2);
    graph.addEdge(1, 3, 1);
    graph.addEdge(2, 3, 5);

    PathResult result = dijkstra(graph, 0);
    CHECK(approximatelyEqual(result.distances[0], 0));
    CHECK(approximatelyEqual(result.distances[1], 3));
    CHECK(approximatelyEqual(result.distances[2], 1));
    CHECK(approximatelyEqual(result.distances[3], 4));
    CHECK(std::isinf(result.distances[4])); // disconnected
    CHECK(result.statesPopped > 0);

    std::vector<int> expected = {0, 2, 1, 3};
    CHECK(result.reconstructPath(3) == expected);
    CHECK(result.reconstructPath(4).empty());

    // Reference-interface wrapper gives the same answer.
    CHECK(approximatelyEqual(ShortestPathEngine::dijkstra(graph, 0).distances[3], 4));

    Graph negative(2, true);
    negative.addEdge(0, 1, -1);
    CHECK(throwsType<std::invalid_argument>([&] { (void)dijkstra(negative, 0); }));
    CHECK(throwsType<std::out_of_range>([&] { (void)dijkstra(graph, 9); }));
}

static void testBellmanFord() {
    Graph graph(5, true);
    graph.addEdge(0, 1, 4);
    graph.addEdge(0, 2, 5);
    graph.addEdge(1, 2, -2);
    graph.addEdge(2, 3, 3);
    graph.addEdge(1, 3, 6);

    PathResult result = bellmanFord(graph, 0);
    CHECK(!result.negativeCycleDetected);
    CHECK(approximatelyEqual(result.distances[0], 0));
    CHECK(approximatelyEqual(result.distances[1], 4));
    CHECK(approximatelyEqual(result.distances[2], 2));
    CHECK(approximatelyEqual(result.distances[3], 5));
    CHECK(std::isinf(result.distances[4]));
    std::vector<int> expected = {0, 1, 2, 3};
    CHECK(result.reconstructPath(3) == expected);
}

static void testNegativeCycle() {
    Graph graph(4, true);
    graph.addEdge(0, 1, 1);
    graph.addEdge(1, 2, -2);
    graph.addEdge(2, 1, -2);
    graph.addEdge(2, 3, 4);

    PathResult result = bellmanFord(graph, 0);
    CHECK(result.negativeCycleDetected);
    CHECK(result.reconstructPath(3).empty());

    // A negative cycle that is NOT reachable from the source is ignored.
    Graph unreachable(4, true);
    unreachable.addEdge(0, 1, 1);
    unreachable.addEdge(2, 3, -5);
    unreachable.addEdge(3, 2, 1);
    CHECK(!bellmanFord(unreachable, 0).negativeCycleDetected);
}

static void testPathReconstruction() {
    std::vector<int> parents = {-1, 0, 1, 2, -1};
    std::vector<int> expected = {0, 1, 2, 3};
    CHECK(reconstructPath(parents, 0, 3) == expected);
    CHECK(reconstructPath(parents, 0, 4).empty()); // unreachable

    std::vector<int> cyclic = {1, 0, -1}; // corrupted parent data must not loop
    CHECK(reconstructPath(cyclic, 2, 0).empty());
    CHECK(throwsType<std::out_of_range>([&] { (void)reconstructPath(parents, 0, 9); }));
}

static void testAStar() {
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
    CHECK(result.found);
    CHECK(approximatelyEqual(result.distance, 2));
    CHECK(!result.path.empty());
    CHECK(result.path.front() == 0);
    CHECK(result.path.back() == 3);
    CHECK(result.statesPopped > 0);

    AStarResult none = aStar(graph, 3, 0); // directed: no way back
    CHECK(!none.found);
    CHECK(none.path.empty());
}

static void testSameSourceAndTarget() {
    Graph graph(2, true);
    graph.addEdge(0, 1, 5);

    AStarResult result = aStar(graph, 0, 0);
    CHECK(result.found);
    CHECK(approximatelyEqual(result.distance, 0));
    CHECK(result.path.size() == 1 && result.path[0] == 0);

    AStarResult d = dijkstraToTarget(graph, 1, 1);
    CHECK(d.found && approximatelyEqual(d.distance, 0));
}

static void testAStarMatchesDijkstra() {
    Graph g = GraphGenerator::geometricGraph(2500, 11);
    std::size_t dPops = 0;
    std::size_t aPops = 0;
    const int pairs[][2] = {{0, 2499}, {17, 1803}, {1200, 45}, {600, 2000}, {2400, 99}};
    for (const auto& p : pairs) {
        AStarResult d = dijkstraToTarget(g, p[0], p[1]);
        AStarResult a = aStar(g, p[0], p[1]);
        CHECK(d.found && a.found);
        CHECK(std::fabs(d.distance - a.distance) < 1e-6);
        // Full Dijkstra agrees with the early-exit variant.
        CHECK(std::fabs(dijkstra(g, p[0]).distances[p[1]] - d.distance) < 1e-6);
        dPops += d.statesPopped;
        aPops += a.statesPopped;
    }
    CHECK(aPops < dPops); // the heuristic must prune the search
}

// ==================== Module C: DSU, Kruskal, max flow ====================

static void testDSU() {
    DisjointSetUnion dsu(5);
    CHECK(dsu.getComponentCount() == 5);
    CHECK(dsu.unite(0, 1));
    CHECK(dsu.unite(2, 3));
    CHECK(!dsu.unite(1, 0)); // already joined
    CHECK(dsu.getComponentCount() == 3);
    CHECK(dsu.find(0) == dsu.find(1));
    CHECK(dsu.find(0) != dsu.find(2));
    CHECK(dsu.unite(1, 3));
    CHECK(dsu.find(0) == dsu.find(2));
    CHECK(dsu.getComponentCount() == 2);
    CHECK(throwsType<std::out_of_range>([&] { (void)dsu.find(5); }));

    DisjointSetUnion big(100000); // path compression keeps this fast
    for (int i = 1; i < 100000; ++i) big.unite(i - 1, i);
    CHECK(big.getComponentCount() == 1);
    CHECK(big.find(0) == big.find(99999));
}

static void testKruskal() {
    Graph g(4, false);
    g.addEdge(0, 1, 1.0);
    g.addEdge(1, 2, 2.0);
    g.addEdge(2, 3, 1.0);
    g.addEdge(0, 3, 4.0);
    g.addEdge(0, 2, 3.0);
    auto mst = NetworkOptimizer::computeKruskalMST(g);
    CHECK(mst.isConnected);
    CHECK(mst.mstEdges.size() == 3);
    CHECK(approximatelyEqual(mst.totalCost, 4.0));

    Graph forest(5, false); // two components -> spanning forest
    forest.addEdge(0, 1, 2.0);
    forest.addEdge(1, 2, 3.0);
    forest.addEdge(3, 4, 1.0);
    auto f = NetworkOptimizer::computeKruskalMST(forest);
    CHECK(!f.isConnected);
    CHECK(f.mstEdges.size() == 3);
    CHECK(approximatelyEqual(f.totalCost, 6.0));

    Graph edgeless(3, false);
    auto e = NetworkOptimizer::computeKruskalMST(edgeless);
    CHECK(!e.isConnected && e.mstEdges.empty());

    Graph single(1, false);
    CHECK(NetworkOptimizer::computeKruskalMST(single).isConnected);

    Graph loops(2, false); // self-loops and parallel edges
    loops.addEdge(0, 0, 0.5);
    loops.addEdge(0, 1, 9.0);
    loops.addEdge(0, 1, 3.0);
    auto l = NetworkOptimizer::computeKruskalMST(loops);
    CHECK(l.mstEdges.size() == 1 && approximatelyEqual(l.totalCost, 3.0));

    Graph directed(2, true);
    CHECK(throwsType<std::logic_error>([&] { (void)NetworkOptimizer::computeKruskalMST(directed); }));
}

static void testMaxFlow() {
    Graph isb(4, true); // 0: Faizabad, 1: G-9, 2: F-10, 3: Blue Area
    isb.addEdge(0, 1, 1.0, 10);
    isb.addEdge(0, 2, 1.0, 10);
    isb.addEdge(1, 2, 1.0, 1);
    isb.addEdge(1, 3, 1.0, 10);
    isb.addEdge(2, 3, 1.0, 10);

    auto res = NetworkOptimizer::computeEdmondsKarp(isb, 0, 3);
    CHECK(res.maxFlow == 20);
    long long cutSum = 0;
    for (const auto& edge : res.minCutEdges) cutSum += edge.capacity;
    CHECK(cutSum == res.maxFlow);
    CHECK(res.minCutEdges.size() == 2);

    // Classic CLRS network, max flow 23.
    Graph clrs(6, true);
    clrs.addEdge(0, 1, 1, 16);
    clrs.addEdge(0, 2, 1, 13);
    clrs.addEdge(1, 2, 1, 10);
    clrs.addEdge(2, 1, 1, 4);
    clrs.addEdge(1, 3, 1, 12);
    clrs.addEdge(3, 2, 1, 9);
    clrs.addEdge(2, 4, 1, 14);
    clrs.addEdge(4, 3, 1, 7);
    clrs.addEdge(3, 5, 1, 20);
    clrs.addEdge(4, 5, 1, 4);
    auto c = NetworkOptimizer::computeEdmondsKarp(clrs, 0, 5);
    CHECK(c.maxFlow == 23);
    cutSum = 0;
    for (const auto& edge : c.minCutEdges) cutSum += edge.capacity;
    CHECK(cutSum == 23);

    Graph disconnected(4, true);
    disconnected.addEdge(0, 1, 1, 5);
    disconnected.addEdge(2, 3, 1, 5);
    auto d = NetworkOptimizer::computeEdmondsKarp(disconnected, 0, 3);
    CHECK(d.maxFlow == 0);
    CHECK(d.minCutEdges.empty());

    CHECK(NetworkOptimizer::computeEdmondsKarp(isb, 2, 2).maxFlow == 0);
    CHECK(throwsType<std::out_of_range>([&] { (void)NetworkOptimizer::computeEdmondsKarp(isb, 0, 9); }));

    Graph undirected(3, false); // undirected edges carry flow both ways
    undirected.addEdge(0, 1, 1, 5);
    undirected.addEdge(1, 2, 1, 3);
    CHECK(NetworkOptimizer::computeEdmondsKarp(undirected, 2, 0).maxFlow == 3);
}

// ==================== Module D: DAG & SCC ====================

static void testTopologicalSort() {
    Graph g(4, true);
    g.addEdge(0, 1);
    g.addEdge(0, 2);
    g.addEdge(1, 3);
    g.addEdge(2, 3);
    CHECK(validTopologicalOrder(g, DagAnalytics::topologicalSort(g)));
    CHECK(!DagAnalytics::hasCycle(g));

    Graph disconnected(5, true);
    disconnected.addEdge(0, 1);
    disconnected.addEdge(2, 3);
    CHECK(validTopologicalOrder(disconnected, DagAnalytics::topologicalSort(disconnected)));

    Graph edgeless(3, true);
    CHECK(DagAnalytics::topologicalSort(edgeless).size() == 3);

    Graph undirected(2, false);
    CHECK(throwsType<std::logic_error>([&] { (void)DagAnalytics::topologicalSort(undirected); }));
}

static void testCycleDetection() {
    Graph g(3, true);
    g.addEdge(0, 1);
    g.addEdge(1, 2);
    g.addEdge(2, 0);
    CHECK(DagAnalytics::hasCycle(g));
    CHECK(DagAnalytics::topologicalSort(g).empty());

    Graph selfLoop(2, true);
    selfLoop.addEdge(0, 0);
    CHECK(DagAnalytics::hasCycle(selfLoop));
}

static void testKosaraju() {
    Graph g(5, true);
    g.addEdge(0, 1);
    g.addEdge(1, 2);
    g.addEdge(2, 0);
    g.addEdge(2, 3);
    g.addEdge(3, 4);
    g.addEdge(4, 3);

    SCCResult result = DagAnalytics::kosarajuSCC(g);
    CHECK(result.count == 2);
    CHECK(result.largestSize == 3);
    CHECK(result.componentOf[0] == result.componentOf[1]);
    CHECK(result.componentOf[1] == result.componentOf[2]);
    CHECK(result.componentOf[3] == result.componentOf[4]);
    CHECK(result.componentOf[0] != result.componentOf[3]);

    Graph undirected(2, false);
    CHECK(throwsType<std::logic_error>([&] { (void)DagAnalytics::kosarajuSCC(undirected); }));
}

static void testDeadEndTrap() {
    Graph g(5, true);
    g.addEdge(0, 1);
    g.addEdge(1, 2);
    g.addEdge(2, 3);
    g.addEdge(3, 2);
    g.addEdge(1, 4);

    SCCResult result = DagAnalytics::kosarajuSCC(g);
    CHECK(result.sinkComponents.size() == 2);
    int trap = result.componentOf[2];
    CHECK(std::find(result.sinkComponents.begin(), result.sinkComponents.end(), trap) !=
          result.sinkComponents.end());
    CHECK(result.deadEndVertices.size() == 1);
    CHECK(!result.deadEndVertices.empty() && result.deadEndVertices[0] == 4);
}

static void testEdgelessSCC() {
    Graph g(4, true);
    SCCResult result = DagAnalytics::kosarajuSCC(g);
    CHECK(result.count == 4);
    CHECK(result.largestSize == 1);
    CHECK(result.deadEndVertices.size() == 4);

    Graph single(1, true);
    CHECK(DagAnalytics::kosarajuSCC(single).count == 1);
}

static void testLargeScale() {
    const int V = 100000;
    Graph chain(V, true);
    for (int i = 0; i < V - 1; i++) chain.addEdge(i, i + 1);

    auto order = DagAnalytics::topologicalSort(chain);
    auto result = DagAnalytics::kosarajuSCC(chain); // iterative DFS: no stack overflow
    CHECK(static_cast<int>(order.size()) == V);
    CHECK(validTopologicalOrder(chain, order));
    CHECK(result.count == V);
    CHECK(result.largestSize == 1);

    chain.addEdge(V - 1, 0); // close the ring -> one giant SCC
    auto ring = DagAnalytics::kosarajuSCC(chain);
    CHECK(ring.count == 1 && ring.largestSize == V);

    Graph big = GraphGenerator::randomGraph(V, 3 * V, false, 100.0);
    auto sp = dijkstra(big, 0);
    CHECK(static_cast<int>(sp.distances.size()) == V);
    auto mst = NetworkOptimizer::computeKruskalMST(big);
    CHECK(mst.mstEdges.size() <= static_cast<std::size_t>(V - 1));
}

int main() {
    std::cout << "=== Graph Analytics Engine - Unit Tests ===\n";

    std::cout << "\n-- Module A: Graph --\n";
    runTest("Graph construction & validation", testGraphConstruction);
    runTest("BFS & bipartite check", testBfsAndBipartite);
    runTest("Adjacency matrix conversion", testAdjacencyMatrix);
    runTest("File loader (valid, malformed, empty, missing)", testLoadFromFile);
    runTest("city_transit.txt dataset", testCityTransitDataset);
    runTest("Deterministic generators", testGenerators);

    std::cout << "\n-- Module B: Shortest paths --\n";
    runTest("Dijkstra", testDijkstra);
    runTest("Bellman-Ford with negative edge", testBellmanFord);
    runTest("Negative-cycle detection", testNegativeCycle);
    runTest("Path reconstruction", testPathReconstruction);
    runTest("A* search", testAStar);
    runTest("Same source and target", testSameSourceAndTarget);
    runTest("A* matches Dijkstra with fewer pops", testAStarMatchesDijkstra);

    std::cout << "\n-- Module C: Network optimisation --\n";
    runTest("Disjoint Set Union", testDSU);
    runTest("Kruskal MST (connected, forest, edgeless)", testKruskal);
    runTest("Edmonds-Karp max flow + min cut", testMaxFlow);

    std::cout << "\n-- Module D: DAG & SCC --\n";
    runTest("Topological sort", testTopologicalSort);
    runTest("Cycle detection (incl. self-loop)", testCycleDetection);
    runTest("Kosaraju SCC", testKosaraju);
    runTest("Dead-end trap detection", testDeadEndTrap);
    runTest("Graph without edges", testEdgelessSCC);
    runTest("Large scale (100,000 vertices)", testLargeScale);

    std::cout << "\n" << (g_checks - g_failures) << "/" << g_checks << " checks passed.\n";
    if (g_failures == 0) {
        std::cout << "All tests passed!\n";
        return 0;
    }
    std::cout << g_failures << " check(s) FAILED.\n";
    return 1;
}
