// ==================== main.cpp (CLI menu & benchmark runner) ====================
//
// Usage:
//   graph_engine                     interactive menu
//   graph_engine --demo              verification demo (6-hub network + one-way roads)
//   graph_engine --file <path>       analyse a graph file (default data/city_transit.txt)
//   graph_engine --maxflow <path> <S> <T>
//   graph_engine --astar [V]         A* vs Dijkstra over 20 random queries
//   graph_engine --benchmark         full scaling benchmark -> data/benchmark_results.csv
//   graph_engine --benchmark-quick   same, only V <= 10,000 (fast smoke run)
//   graph_engine --help

#include <chrono>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "../include/DagAnalytics.hpp"
#include "../include/Graph.hpp"
#include "../include/NetworkOpt.hpp"
#include "../include/ShortestPath.hpp"

namespace {

const std::string DEFAULT_GRAPH_FILE = "data/city_transit.txt";
const std::string BENCHMARK_CSV = "data/benchmark_results.csv";
const std::string ASTAR_CSV = "data/astar_vs_dijkstra.csv";

using Clock = std::chrono::steady_clock;

// Run fn once and return its wall-clock time in milliseconds.
double timeMs(const std::function<void()>& fn) {
    auto t1 = Clock::now();
    fn();
    auto t2 = Clock::now();
    return std::chrono::duration<double, std::milli>(t2 - t1).count();
}

double timeUs(const std::function<void()>& fn) {
    auto t1 = Clock::now();
    fn();
    auto t2 = Clock::now();
    return std::chrono::duration<double, std::micro>(t2 - t1).count();
}

// Same signature as the reference driver; delegates to the shared generator.
Graph generateRandomGraph(int V, int E, bool directed, double maxWeight,
                          unsigned int seed = 42) {
    return GraphGenerator::randomGraph(V, E, directed, maxWeight, seed);
}

bool hasNegativeWeight(const Graph& g) {
    for (int u = 0; u < g.getNumVertices(); ++u) {
        for (const Edge& e : g.getNeighbors(u)) {
            if (e.weight < 0) return true;
        }
    }
    return false;
}

void printPath(const std::vector<int>& path) {
    if (path.empty()) {
        std::cout << "(unreachable)\n";
        return;
    }
    for (std::size_t i = 0; i < path.size(); ++i) {
        std::cout << path[i] << (i + 1 < path.size() ? " -> " : "\n");
    }
}

// --------------------------------------------------
// Module C: max flow report
// --------------------------------------------------
void runMaxFlowAnalysis(const Graph& g, int source, int sink) {
    try {
        auto res = NetworkOptimizer::computeEdmondsKarp(g, source, sink);
        std::cout << "[Edmonds-Karp] Max passenger throughput ("
                  << source << " -> " << sink << "): " << res.maxFlow << "\n";

        if (res.minCutEdges.empty()) {
            std::cout << "  Bottleneck (min-cut) edges: none\n";
            return;
        }

        long long cutSum = 0;
        std::cout << "  Bottleneck (min-cut) edges (" << res.minCutEdges.size() << "):\n";
        for (const auto& edge : res.minCutEdges) {
            cutSum += edge.capacity;
            std::cout << "    " << edge.u << " -> " << edge.v
                      << " (capacity: " << edge.capacity << ")\n";
        }
        std::cout << "  Total min-cut capacity: " << cutSum
                  << (cutSum == res.maxFlow ? "  (= max flow, verified)\n" : "  (MISMATCH)\n");
    } catch (const std::exception& ex) {
        std::cout << "[Error] " << ex.what() << "\n";
    }
}

// --------------------------------------------------
// Module D: SCC report
// --------------------------------------------------
void printSCCReport(const Graph& g) {
    SCCResult scc = DagAnalytics::kosarajuSCC(g);
    std::cout << "[Kosaraju SCC] Components: " << scc.count
              << " | Largest strongly connected core: " << scc.largestSize
              << " vertices\n";

    std::cout << "  Dead-end stations (no outgoing road): ";
    if (scc.deadEndVertices.empty()) {
        std::cout << "none\n";
    } else {
        std::cout << scc.deadEndVertices.size() << " [";
        for (std::size_t i = 0; i < scc.deadEndVertices.size() && i < 10; ++i) {
            std::cout << (i ? ", " : "") << scc.deadEndVertices[i];
        }
        std::cout << (scc.deadEndVertices.size() > 10 ? ", ...]\n" : "]\n");
    }

    // A sink SCC that is not the whole graph is a trap: once a vehicle
    // enters it, it can never get back to the rest of the network.
    std::size_t traps = (scc.count > 1) ? scc.sinkComponents.size() : 0;
    std::cout << "  Trap regions (sink SCCs you cannot leave): " << traps << "\n";
    std::cout << "  Network strongly connected: " << (scc.count == 1 ? "Yes" : "No") << "\n";
}

// --------------------------------------------------
// Full analysis of one graph
// --------------------------------------------------
void analyseGraph(const Graph& g, const std::string& name) {
    const int V = g.getNumVertices();
    std::cout << "\n=== Analysis of " << name << " ===\n";
    std::cout << "Vertices: " << V << " | Edges: " << g.getNumEdges()
              << " | " << (g.isDirected() ? "Directed" : "Undirected")
              << " | " << (g.isDense() ? "Dense (E > V^2/4)" : "Sparse") << "\n";

    // BFS + bipartite
    auto [hops, bipartite] = g.bfsAndBipartiteCheck(0);
    int reached = 0;
    int maxHops = 0;
    for (int h : hops) {
        if (h >= 0) {
            ++reached;
            maxHops = std::max(maxHops, h);
        }
    }
    std::cout << "[BFS] From 0: reached " << reached << "/" << V
              << " vertices, max hops " << maxHops
              << " | Bipartite (component of 0): " << (bipartite ? "Yes" : "No") << "\n";

    // Shortest paths
    const bool negative = hasNegativeWeight(g);
    PathResult sp;
    if (!negative) {
        sp = ShortestPath::dijkstra(g, 0);
        std::cout << "[Dijkstra] ";
    } else {
        sp = ShortestPath::bellmanFord(g, 0);
        std::cout << "[Bellman-Ford] (negative weights present) ";
    }
    if (sp.negativeCycleDetected) {
        std::cout << "Negative cycle reachable from 0 - distances undefined.\n";
    } else {
        int far = 0;
        for (int v = 0; v < V; ++v) {
            if (std::isfinite(sp.distances[v]) && sp.distances[v] > sp.distances[far]) far = v;
        }
        std::cout << "Farthest station from 0 is " << far << " at distance "
                  << sp.distances[far] << "\n  Path: ";
        printPath(sp.reconstructPath(far));
    }

    if (!negative) {
        auto bf = ShortestPath::bellmanFord(g, 0);
        bool same = !bf.negativeCycleDetected;
        for (int v = 0; v < V && same; ++v) {
            double a = bf.distances[v];
            double b = sp.distances[v];
            same = (std::isinf(a) && std::isinf(b)) || std::fabs(a - b) < 1e-6;
        }
        std::cout << "[Bellman-Ford] Cross-check with Dijkstra: "
                  << (same ? "identical distances" : "MISMATCH") << "\n";
    }

    if (!g.isDirected()) {
        auto mst = NetworkOptimizer::computeKruskalMST(g);
        std::cout << "[Kruskal MST] Total fibre backbone cost: " << mst.totalCost
                  << " | Edges used: " << mst.mstEdges.size()
                  << " | Connected: " << (mst.isConnected ? "Yes" : "No (spanning forest)") << "\n";
    } else {
        auto topo = DagAnalytics::topologicalSort(g);
        if (topo.empty()) {
            std::cout << "[Kahn Topological Sort] Cycle detected - no valid schedule.\n";
        } else {
            std::cout << "[Kahn Topological Sort] Valid schedule found, first tasks: ";
            for (std::size_t i = 0; i < topo.size() && i < 10; ++i) {
                std::cout << (i ? ", " : "") << topo[i];
            }
            std::cout << (topo.size() > 10 ? ", ...\n" : "\n");
        }
        printSCCReport(g);
    }

    runMaxFlowAnalysis(g, 0, V - 1);
}

// --------------------------------------------------
// Demo: reference verification network + directed road network
// --------------------------------------------------
void runDemo() {
    std::cout << "\n=== Verification demo ===\n";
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

    auto sp = ShortestPathEngine::dijkstra(cityNet, 0);
    std::cout << "[Dijkstra] Shortest distance 0 -> 5: " << sp.distances[5] << " km | Path: ";
    printPath(sp.reconstructPath(5));

    auto mst = NetworkOptimizer::computeKruskalMST(cityNet);
    std::cout << "[Kruskal MST] Total fibre backbone cost: $" << mst.totalCost
              << "M | Connected: " << (mst.isConnected ? "Yes" : "No") << "\n";

    runMaxFlowAnalysis(cityNet, 0, 5);

    // Negative weights (regenerative braking credits) for Bellman-Ford.
    Graph energy(4, true);
    energy.addEdge(0, 1, 4.0);
    energy.addEdge(0, 2, 5.0);
    energy.addEdge(1, 2, -3.0);
    energy.addEdge(2, 3, 2.0);
    auto bf = ShortestPathEngine::bellmanFord(energy, 0);
    std::cout << "[Bellman-Ford] Energy cost 0 -> 3 with braking credits: "
              << bf.distances[3] << " | Path: ";
    printPath(bf.reconstructPath(3));

    Graph arbitrage(3, true);
    arbitrage.addEdge(0, 1, 1.0);
    arbitrage.addEdge(1, 2, -2.0);
    arbitrage.addEdge(2, 1, 1.0);
    std::cout << "[Bellman-Ford] Arbitrage loop detected: "
              << (ShortestPathEngine::bellmanFord(arbitrage, 0).negativeCycleDetected ? "Yes" : "No")
              << "\n";

    // Maintenance schedule (DAG).
    Graph maintenance(6, true);
    maintenance.addEdge(5, 2);
    maintenance.addEdge(5, 0);
    maintenance.addEdge(4, 0);
    maintenance.addEdge(4, 1);
    maintenance.addEdge(2, 3);
    maintenance.addEdge(3, 1);
    std::cout << "[Kahn Topological Sort] Maintenance order: ";
    printPath(DagAnalytics::topologicalSort(maintenance));

    // One-way road network for Kosaraju.
    std::cout << "\nOne-way road network (V=1000, E=1500, seed 7):\n";
    Graph roads = generateRandomGraph(1000, 1500, true, 10.0, 7);
    printSCCReport(roads);
}

// --------------------------------------------------
// Task 3: A* vs Dijkstra
// --------------------------------------------------
void runAStarComparison(int V = 10000, int queries = 20, unsigned int seed = 2026) {
    std::cout << "\n=== Task 3: A* vs Dijkstra (" << queries << " random queries) ===\n";
    Graph g = GraphGenerator::geometricGraph(V, seed);
    std::cout << "Road-like geometric graph: V=" << g.getNumVertices()
              << ", E=" << g.getNumEdges() << " (weights >= Euclidean length)\n\n";

    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> pick(0, V - 1);

    std::ofstream csv(ASTAR_CSV);
    if (csv) {
        csv << "Query,Source,Target,Distance,Dijkstra_Pops,AStar_Pops,Dijkstra_us,AStar_us\n";
    }

    std::cout << std::left << std::setw(4) << "#" << std::setw(8) << "S" << std::setw(8) << "T"
              << std::right << std::setw(10) << "Dist" << std::setw(12) << "Dijk pops"
              << std::setw(12) << "A* pops" << std::setw(12) << "Dijk us"
              << std::setw(12) << "A* us" << "\n";

    std::size_t totalDPops = 0;
    std::size_t totalAPops = 0;
    double totalDUs = 0;
    double totalAUs = 0;
    int mismatches = 0;
    const int REPEATS = 3; // best of 3 to reduce timer noise

    for (int q = 1; q <= queries; ++q) {
        int s = pick(rng);
        int t = pick(rng);

        AStarResult d;
        AStarResult a;
        double dUs = std::numeric_limits<double>::infinity();
        double aUs = std::numeric_limits<double>::infinity();
        for (int r = 0; r < REPEATS; ++r) {
            dUs = std::min(dUs, timeUs([&] { d = ShortestPath::dijkstraToTarget(g, s, t); }));
            aUs = std::min(aUs, timeUs([&] { a = ShortestPath::aStar(g, s, t); }));
        }

        if (d.found != a.found || (d.found && std::fabs(d.distance - a.distance) > 1e-6)) {
            ++mismatches;
        }

        totalDPops += d.statesPopped;
        totalAPops += a.statesPopped;
        totalDUs += dUs;
        totalAUs += aUs;

        std::cout << std::left << std::setw(4) << q << std::setw(8) << s << std::setw(8) << t
                  << std::right << std::fixed << std::setprecision(2) << std::setw(10) << d.distance
                  << std::setw(12) << d.statesPopped << std::setw(12) << a.statesPopped
                  << std::setprecision(1) << std::setw(12) << dUs << std::setw(12) << aUs << "\n";

        if (csv) {
            csv << q << "," << s << "," << t << "," << d.distance << "," << d.statesPopped << ","
                << a.statesPopped << "," << dUs << "," << aUs << "\n";
        }
    }

    std::cout << "\nAverage pops   : Dijkstra " << totalDPops / queries
              << " | A* " << totalAPops / queries << "\n";
    std::cout << std::setprecision(1)
              << "Average time   : Dijkstra " << totalDUs / queries << " us | A* "
              << totalAUs / queries << " us\n";
    if (totalAPops > 0 && totalAUs > 0) {
        std::cout << std::setprecision(2) << "A* pops " << static_cast<double>(totalDPops) / totalAPops
                  << "x fewer states and runs " << totalDUs / totalAUs << "x faster.\n";
    }
    std::cout << "Optimal distances match on all queries: " << (mismatches == 0 ? "Yes" : "NO")
              << "\n";
    if (csv) std::cout << "Per-query results written to " << ASTAR_CSV << "\n";
    std::cout << std::defaultfloat;
}

// --------------------------------------------------
// Task 4: empirical scaling benchmark
// --------------------------------------------------
void runScalingBenchmark(bool quick) {
    std::vector<int> sizes = {1000, 5000, 10000, 50000, 100000};
    if (quick) sizes = {1000, 5000, 10000};
    const int densities[] = {3, 20};

    std::ofstream csv(BENCHMARK_CSV);
    if (!csv) {
        std::cout << "[Error] Cannot open " << BENCHMARK_CSV
                  << " (run from the project root so data/ exists)\n";
        return;
    }
    csv << "Algorithm,Vertices,Edges,Topology,Time_ms,Complexity\n";
    csv << std::fixed << std::setprecision(3);

    std::cout << "\n=== Task 4: scaling benchmark -> " << BENCHMARK_CSV << " ===\n";
    std::cout << std::fixed << std::setprecision(2);

    auto record = [&](const std::string& algo, int V, std::size_t E, const std::string& topo,
                      double ms, const std::string& big_o) {
        csv << algo << "," << V << "," << E << "," << topo << "," << ms << "," << big_o << "\n";
        csv.flush();
        std::cout << "  " << std::left << std::setw(16) << algo << std::right << std::setw(12)
                  << ms << " ms   " << big_o << "\n";
    };

    for (int V : sizes) {
        for (int density : densities) {
            const int E = V * density;
            const std::string topo = (density == 3) ? "Sparse" : "Dense";
            std::cout << "\nV=" << V << ", E=" << E << " (" << topo << ")\n";

            {
                Graph g = generateRandomGraph(V, E, false, 100.0);
                const std::size_t m = g.getNumEdges();

                record("BFS", V, m, topo,
                       timeMs([&] { (void)g.bfsAndBipartiteCheck(0); }), "O(V+E)");
                record("Dijkstra", V, m, topo,
                       timeMs([&] { (void)ShortestPath::dijkstra(g, 0); }), "O((V+E)logV)");
                record("BellmanFord", V, m, topo,
                       timeMs([&] { (void)ShortestPath::bellmanFord(g, 0); }), "O(VE)");
                record("Kruskal", V, m, topo,
                       timeMs([&] { (void)NetworkOptimizer::computeKruskalMST(g); }), "O(ElogE)");
                record("EdmondsKarp", V, m, topo,
                       timeMs([&] { (void)NetworkOptimizer::computeEdmondsKarp(g, 0, V - 1); }),
                       "O(VE^2)");
            }
            {
                Graph g = generateRandomGraph(V, E, true, 100.0);
                record("Kosaraju", V, g.getNumEdges(), topo,
                       timeMs([&] { (void)DagAnalytics::kosarajuSCC(g); }), "O(V+E)");
            }
            {
                Graph dag = GraphGenerator::randomDAG(V, E);
                record("TopologicalSort", V, dag.getNumEdges(), topo,
                       timeMs([&] { (void)DagAnalytics::topologicalSort(dag); }), "O(V+E)");
            }
        }
    }

    std::cout << std::defaultfloat << "\nBenchmark complete. Results in " << BENCHMARK_CSV
              << "\nPlot with: python report/plot_benchmarks.py\n";
}

// Reference-style quick benchmark (V = 50,000, E = 250,000).
void runQuickLargeBenchmark() {
    const int V_LARGE = 50000;
    const int E_LARGE = 250000;
    std::cout << "\nGenerating synthetic benchmark graph (V=" << V_LARGE << ", E=" << E_LARGE
              << ")...\n";
    Graph largeGraph = generateRandomGraph(V_LARGE, E_LARGE, false, 100.0);

    double dijkstraMs = timeMs([&] { (void)ShortestPathEngine::dijkstra(largeGraph, 0); });
    double kruskalMs = timeMs([&] { (void)NetworkOptimizer::computeKruskalMST(largeGraph); });

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "[Benchmark] Dijkstra execution time   : " << dijkstraMs << " ms\n";
    std::cout << "[Benchmark] Kruskal MST execution time: " << kruskalMs << " ms\n";
    std::cout << std::defaultfloat;
}

// --------------------------------------------------
// Interactive helpers
// --------------------------------------------------

// Reads an int; returns false on end of input.
bool readInt(const std::string& prompt, int& out) {
    while (true) {
        std::cout << prompt;
        if (std::cin >> out) return true;
        if (std::cin.eof()) return false;
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cout << "Please enter a whole number.\n";
    }
}

bool readLine(const std::string& prompt, std::string& out) {
    std::cout << prompt;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    if (!std::getline(std::cin, out)) return false;
    return true;
}

void printUsage() {
    std::cout << "Usage:\n"
                 "  graph_engine                         interactive menu\n"
                 "  graph_engine --demo                  verification demo\n"
                 "  graph_engine --file [path]           analyse a graph file\n"
                 "  graph_engine --maxflow <path> <S> <T> max flow + min cut\n"
                 "  graph_engine --astar [V]             A* vs Dijkstra, 20 queries\n"
                 "  graph_engine --benchmark             full scaling benchmark\n"
                 "  graph_engine --benchmark-quick       scaling benchmark up to V=10,000\n";
}

void runMenu() {
    Graph loaded = Graph(1);
    std::string loadedName;

    while (true) {
        std::cout << "\n=========== MENU ===========\n"
                     " 1. Verification demo\n"
                     " 2. Load & analyse graph file\n"
                     " 3. Max flow query on loaded graph\n"
                     " 4. A* vs Dijkstra (Task 3)\n"
                     " 5. Full scaling benchmark (Task 4)\n"
                     " 6. Quick scaling benchmark (V <= 10,000)\n"
                     " 7. Large benchmark (V=50k, E=250k)\n"
                     " 0. Exit\n";
        int choice = 0;
        if (!readInt("Choice: ", choice)) return;

        try {
            switch (choice) {
                case 0:
                    return;
                case 1:
                    runDemo();
                    break;
                case 2: {
                    std::string path;
                    if (!readLine("File path [" + DEFAULT_GRAPH_FILE + "]: ", path)) return;
                    if (path.empty()) path = DEFAULT_GRAPH_FILE;
                    loaded = Graph::loadFromFile(path);
                    loadedName = path;
                    analyseGraph(loaded, path);
                    break;
                }
                case 3: {
                    if (loadedName.empty()) {
                        loaded = Graph::loadFromFile(DEFAULT_GRAPH_FILE);
                        loadedName = DEFAULT_GRAPH_FILE;
                        std::cout << "Loaded " << loadedName << "\n";
                    }
                    int s = 0;
                    int t = 0;
                    std::string prompt = "Source S (0-" +
                                         std::to_string(loaded.getNumVertices() - 1) + "): ";
                    if (!readInt(prompt, s) || !readInt("Sink T: ", t)) return;
                    runMaxFlowAnalysis(loaded, s, t);
                    break;
                }
                case 4:
                    runAStarComparison();
                    break;
                case 5:
                    runScalingBenchmark(false);
                    break;
                case 6:
                    runScalingBenchmark(true);
                    break;
                case 7:
                    runQuickLargeBenchmark();
                    break;
                default:
                    std::cout << "Unknown option.\n";
            }
        } catch (const std::exception& ex) {
            std::cout << "[Error] " << ex.what() << "\n";
        }
    }
}

} // namespace

int main(int argc, char* argv[]) {
    std::cout << "=== Smart City Graph Analytics Engine (C++17) ===\n";

    try {
        if (argc < 2) {
            runMenu();
            return 0;
        }

        const std::string cmd = argv[1];
        if (cmd == "--help" || cmd == "-h") {
            printUsage();
        } else if (cmd == "--demo") {
            runDemo();
        } else if (cmd == "--file") {
            std::string path = (argc > 2) ? argv[2] : DEFAULT_GRAPH_FILE;
            analyseGraph(Graph::loadFromFile(path), path);
        } else if (cmd == "--maxflow" && argc > 4) {
            runMaxFlowAnalysis(Graph::loadFromFile(argv[2]), std::stoi(argv[3]),
                               std::stoi(argv[4]));
        } else if (cmd == "--astar") {
            runAStarComparison(argc > 2 ? std::stoi(argv[2]) : 10000);
        } else if (cmd == "--benchmark") {
            runScalingBenchmark(false);
        } else if (cmd == "--benchmark-quick") {
            runScalingBenchmark(true);
        } else {
            printUsage();
            return 1;
        }
    } catch (const std::exception& ex) {
        std::cerr << "[Error] " << ex.what() << "\n";
        return 1;
    }
    return 0;
}
