#include "../include/DagAnalytics.hpp"
#include <iostream>
#include <cassert>
#include <vector>
#include <algorithm>

using namespace std;

// Check whether a topological ordering is valid
bool validTopologicalOrder(
    const Graph& g,
    const vector<int>& order
) {
    int V = g.getNumVertices();

    if (static_cast<int>(order.size()) != V)
        return false;

    vector<int> position(V, -1);

    for (int i = 0; i < V; i++) {

        int v = order[i];

        if (v < 0 || v >= V || position[v] != -1)
            return false;

        position[v] = i;
    }

    for (int u = 0; u < V; u++) {
        for (const auto& edge : g.getNeighbors(u)) {

            if (position[u] >= position[edge.to])
                return false;
        }
    }

    return true;
}

int main() {

    // TC01: Directed acyclic graph
    {
        Graph g(4, true);

        g.addEdge(0, 1);
        g.addEdge(0, 2);
        g.addEdge(1, 3);
        g.addEdge(2, 3);

        auto order = DagAnalytics::topologicalSort(g);

        assert(validTopologicalOrder(g, order));
        assert(!DagAnalytics::hasCycle(g));

        cout << "PASS: Topological sort\n";
    }

    // TC02: Directed cycle
    {
        Graph g(3, true);

        g.addEdge(0, 1);
        g.addEdge(1, 2);
        g.addEdge(2, 0);

        assert(DagAnalytics::hasCycle(g));
        assert(DagAnalytics::topologicalSort(g).empty());

        cout << "PASS: Cycle detection\n";
    }

    // TC03: Disconnected graph
    {
        Graph g(5, true);

        g.addEdge(0, 1);
        g.addEdge(2, 3);

        auto order = DagAnalytics::topologicalSort(g);

        assert(validTopologicalOrder(g, order));

        cout << "PASS: Disconnected DAG\n";
    }

    // TC04: Self-loop
    {
        Graph g(2, true);

        g.addEdge(0, 0);

        assert(DagAnalytics::hasCycle(g));

        cout << "PASS: Self-loop detection\n";
    }

    // TC05: Multiple SCCs
    {
        Graph g(5, true);

        g.addEdge(0, 1);
        g.addEdge(1, 2);
        g.addEdge(2, 0);

        g.addEdge(2, 3);

        g.addEdge(3, 4);
        g.addEdge(4, 3);

        SCCResult result = DagAnalytics::kosarajuSCC(g);

        assert(result.count == 2);
        assert(result.largestSize == 3);

        assert(result.componentOf[0] ==
               result.componentOf[1]);

        assert(result.componentOf[1] ==
               result.componentOf[2]);

        assert(result.componentOf[3] ==
               result.componentOf[4]);

        assert(result.componentOf[0] !=
               result.componentOf[3]);

        cout << "PASS: Kosaraju SCC\n";
    }

    // TC06: Dead-end trap
    {
        Graph g(5, true);

        g.addEdge(0, 1);
        g.addEdge(1, 2);
        g.addEdge(2, 3);
        g.addEdge(3, 2);
        g.addEdge(1, 4);

        SCCResult result = DagAnalytics::kosarajuSCC(g);

        assert(result.sinkComponents.size() == 2);

        int trap = result.componentOf[2];

        assert(find(result.sinkComponents.begin(),
                    result.sinkComponents.end(),
                    trap) != result.sinkComponents.end());

        assert(result.deadEndVertices.size() == 1);

        assert(result.deadEndVertices[0] == 4);

        cout << "PASS: Dead-end detection\n";
    }

    // TC07: Graph without edges
    {
        Graph g(4, true);

        SCCResult result = DagAnalytics::kosarajuSCC(g);

        assert(result.count == 4);
        assert(result.largestSize == 1);
        assert(result.deadEndVertices.size() == 4);

        cout << "PASS: Graph without edges\n";
    }

    // TC08: Large-scale graph
    {
        const int V = 100000;

        Graph g(V, true);

        for (int i = 0; i < V - 1; i++) {
            g.addEdge(i, i + 1);
        }

        auto order = DagAnalytics::topologicalSort(g);
        auto result = DagAnalytics::kosarajuSCC(g);

        assert(static_cast<int>(order.size()) == V);
        assert(validTopologicalOrder(g, order));
        assert(result.count == V);
        assert(result.largestSize == 1);

        cout << "PASS: 100,000 vertices\n";
    }

    cout << "\nAll DagAnalytics tests passed!\n";

    return 0;
}