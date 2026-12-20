#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include "../include/Graph.hpp"
#include "../include/ShortestPath.hpp"
#include "../include/NetworkOpt.hpp"
#include "../include/DagAnalytics.hpp"
using namespace std;
Graph generateRandomGraph(int V, int E, bool directed, double maxWeight, unsigned int seed = 42) {
    Graph g(V, directed);
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> vertDist(0, V - 1);
    std::uniform_real_distribution<double> weightDist(1.0, maxWeight);
    std::uniform_int_distribution<int> capDist(10, 100);

    for (int i = 0; i < E; ++i) {
        int u = vertDist(rng);
        int v = vertDist(rng);
        if (u != v) {
            g.addEdge(u, v, weightDist(rng), capDist(rng));
        }
    }
    return g;
}

void runMaxFlowAnalysis(const Graph& g, int source, int sink) {
    try {
        auto res = NetworkOptimizer::computeEdmondsKarp(g, source, sink);
        std::cout << "[Edmonds-Karp] Max Passenger Throughput ("
                  << source << " -> " << sink << "): " << res.maxFlow << "\n";

        if (res.minCutEdges.empty()) {
            std::cout << "  Bottleneck (Min-Cut) Edges: None\n";
            return;
        }

        long long cutSum = 0;
        std::cout << "  Bottleneck (Min-Cut) Edges (" << res.minCutEdges.size() << "):\n";
        for (const auto& edge : res.minCutEdges) {
            cutSum += edge.capacity;
            std::cout << "    " << edge.u << " -> " << edge.v
                      << " (capacity: " << edge.capacity << ")\n";
        }
        std::cout << "  Total Min-Cut Capacity: " << cutSum << "\n";
    } catch (const std::out_of_range& ex) {
        std::cout << "[Error] " << ex.what() << "\n";
    }
}

int main() {
    std::cout << "=== Smart City Graph Analytics Engine (C++17) ===\n\n";

    // 1. Small Verification Network (6 Transit Hubs)
    Graph cityNet(6, false);
    cityNet.addEdge(0, 1, 4.5, 50);
    cityNet.addEdge(0, 2, 2.0, 40);
    cityNet.addEdge(1, 2, 1.5, 30);
    cityNet.addEdge(1, 3, 5.0, 45);
    cityNet.addEdge(2, 3, 8.0, 60);
    cityNet.addEdge(2, 4, 10.0, 35);
    cityNet.addEdge(3, 4, 2.5, 50);
    cityNet.addEdge(3, 5, 6.0, 40);
    cityNet.addEdge(4, 5, 3.0, 55);

    auto sp = ShortestPath::dijkstra(cityNet, 0);
    auto path = ShortestPath::reconstructPath(sp.parents,0,5);
    std::cout << "[Dijkstra] Shortest distance 0 -> 5: " << sp.distances[5] << " km | Path: ";
    for (std::size_t i = 0; i < path.size(); ++i) {
        std::cout << path[i] << (i + 1 < path.size() ? " -> " : "\n");
    }

    auto mst = NetworkOptimizer::computeKruskalMST(cityNet);
    std::cout << "[Kruskal MST] Total Fiber Backbone Cost: $" << mst.totalCost
              << "M | Connected: " << (mst.isConnected ? "Yes" : "No") << "\n";

    runMaxFlowAnalysis(cityNet, 0, 5);
    std::cout << "\n";

    // 2. Interactive Rush-Hour Max Flow Query on cityNet
    int source = 0;
    int sink = 0;
    std::cout << "Run custom Edmonds-Karp query on cityNet (vertices 0 to "
              << (cityNet.getNumVertices() - 1) << ").\n";
    std::cout << "Enter source station S and sink station T: ";
    if (std::cin >> source >> sink) {
        runMaxFlowAnalysis(cityNet, source, sink);
    } else {
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cout << "[Info] Skipping custom query (non-integer input).\n";
    }
    std::cout << "\n";

    // 3. Large-Scale Performance Benchmark (V = 50,000, E = 250,000)
    const int V_LARGE = 50000;
    const int E_LARGE = 250000;
    std::cout << "Generating synthetic benchmark graph (V=" << V_LARGE << ", E=" << E_LARGE << ")...\n";
    Graph largeGraph = generateRandomGraph(V_LARGE, E_LARGE, false, 100.0);

    auto t1 = std::chrono::high_resolution_clock::now();
    auto largeSP = ShortestPath::dijkstra(largeGraph, 0);
    auto t2 = std::chrono::high_resolution_clock::now();
    double dijkstraMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
    (void)largeSP;

    auto t3 = std::chrono::high_resolution_clock::now();
    auto largeMST = NetworkOptimizer::computeKruskalMST(largeGraph);
    auto t4 = std::chrono::high_resolution_clock::now();
    double kruskalMs = std::chrono::duration<double, std::milli>(t4 - t3).count();
    (void)largeMST;

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "[Benchmark] Dijkstra Execution Time : " << dijkstraMs << " ms\n";
    std::cout << "[Benchmark] Kruskal MST Execution Time: " << kruskalMs << " ms\n";

    return 0;
}
