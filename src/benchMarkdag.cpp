#include "../include/DagAnalytics.hpp"

#include <iostream>
#include <fstream>
#include <chrono>
#include <random>
#include <algorithm>

using namespace std;
using namespace std::chrono;

// Generate a random directed graph
Graph generateGraph(int V, int E, bool dag) {

    Graph g(V, true);

    mt19937 rng(42);

    uniform_int_distribution<int> dist(0, V - 1);

    int added = 0;

    while (added < E) {

        int u = dist(rng);
        int v = dist(rng);

        if (u == v)
            continue;

        // For a DAG, edges always go
        // from smaller to larger vertices
        if (dag && u > v) {
            swap(u, v);
        }

        g.addEdge(u, v);

        added++;
    }

    return g;
}

int main() {

    int sizes[] = {
        1000, 5000, 10000, 50000, 100000
    };

    int densities[] = {3, 20};

    ofstream file("data/benchmark_member4.csv");

    if (!file.is_open()) {
        cerr << "Cannot open benchmark file\n";
        return 1;
    }

    file << "Algorithm,Vertices,Edges,Topology,Time_us\n";

    for (int V : sizes) {

        for (int density : densities) {

            int E = V * density;

            string topology =
                (density == 3) ? "Sparse" : "Dense";

            cout << "\nVertices: " << V
                 << ", Edges: " << E << endl;

            // Benchmark topological sort on a DAG
            {
                Graph dag = generateGraph(V, E, true);

                auto start = steady_clock::now();

                auto order =
                    DagAnalytics::topologicalSort(dag);

                auto end = steady_clock::now();

                double time =
                    duration<double, micro>(end - start).count();

                cout << "Topological Sort: "
                     << time << " us"
                     << " | Processed: " << order.size()
                     << endl;

                file << "TopologicalSort,"
                     << V << "," << E << ","
                     << topology << "," << time << "\n";
            }

            // Benchmark on a general directed graph
            {
                Graph g = generateGraph(V, E, false);

                // Cycle detection
                auto start = steady_clock::now();

                bool cycle = DagAnalytics::hasCycle(g);

                auto end = steady_clock::now();

                double time =
                    duration<double, micro>(end - start).count();

                cout << "Cycle Detection: "
                     << time << " us"
                     << " | Cycle: " << boolalpha << cycle
                     << endl;

                file << "CycleDetection,"
                     << V << "," << E << ","
                     << topology << "," << time << "\n";

                // Kosaraju SCC
                start = steady_clock::now();

                SCCResult result =
                    DagAnalytics::kosarajuSCC(g);

                end = steady_clock::now();

                time =
                    duration<double, micro>(end - start).count();

                cout << "Kosaraju SCC: "
                     << time << " us"
                     << " | Components: " << result.count
                     << " | Largest: " << result.largestSize
                     << endl;

                file << "Kosaraju,"
                     << V << "," << E << ","
                     << topology << "," << time << "\n";
            }
        }
    }

    file.close();

    cout << "\nBenchmark completed!\n";

    return 0;
}