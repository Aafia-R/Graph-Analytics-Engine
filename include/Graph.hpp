// #ifndef DAG_ANALYTICS_HPP
// #define DAG_ANALYTICS_HPP

// #include "Graph.hpp"
// #include <vector>
// #include <queue>
// #include <stdexcept>
// #include <algorithm>
// #include <utility>
// #include <cstddef>



// struct SCCResult {
//     std::vector<std::vector<int>> components;
//     std::vector<int> componentOf;

//     int count = 0;
//     int largestSize = 0;
//     std::vector<int> sinkComponents;
//     std::vector<int> deadEndVertices;
// };

// class DagAnalytics {
// public:

//     // Kahn's Topological Sort
//     static std::vector<int> topologicalSort(const Graph& g) {

//         if (!g.isDirected()) {
//             throw std::logic_error(
//                 "Topological sort requires a directed graph."
//             );
//         }

//         int V = g.getNumVertices();

//         std::vector<int> inDegree(V, 0);
//         std::vector<int> topoOrder;
//         std::queue<int> q;

//         // Calculate in-degree of each vertex
//         for (int u = 0; u < V; u++) {
//             for (const auto& edge : g.getNeighbors(u)) {
//                 inDegree[edge.to]++;
//             }
//         }

//         // Insert vertices with zero in-degree
//         for (int i = 0; i < V; i++) {
//             if (inDegree[i] == 0) {
//                 q.push(i);
//             }
//         }

//         // Process vertices
//         while (!q.empty()) {

//             int u = q.front();
//             q.pop();

//             topoOrder.push_back(u);

//             for (const auto& edge : g.getNeighbors(u)) {

//                 int v = edge.to;

//                 inDegree[v]--;

//                 if (inDegree[v] == 0) {
//                     q.push(v);
//                 }
//             }
//         }

//         // If not all vertices are processed,
//         // the graph contains a cycle
//         if (static_cast<int>(topoOrder.size()) != V) {
//             return {};
//         }

//         return topoOrder;
//     }

//     // Directed cycle detection using Kahn's algorithm
//     static bool hasCycle(const Graph& g) {
//         return topologicalSort(g).empty();
//     }

//     static SCCResult kosarajuSCC(const Graph& g) {

//     if (!g.isDirected()) {
//         throw std::logic_error(
//             "Kosaraju requires a directed graph."
//         );
//     }

//     int V = g.getNumVertices();

//     std::vector<bool> visited(V, false);
//     std::vector<int> finishOrder;

//     // Phase 1: DFS and finishing order
//     for (int start = 0; start < V; start++) {

//         if (visited[start])
//             continue;

//         std::vector<std::pair<int, std::size_t>> st;

//         st.push_back({start, 0});
//         visited[start] = true;

//         while (!st.empty()) {

//             int u = st.back().first;
//             std::size_t& i = st.back().second;

//             const auto& neighbors = g.getNeighbors(u);

//             if (i < neighbors.size()) {

//                 int v = neighbors[i].to;
//                 i++;

//                 if (!visited[v]) {
//                     visited[v] = true;
//                     st.push_back({v, 0});
//                 }

//             } else {

//                 finishOrder.push_back(u);
//                 st.pop_back();
//             }
//         }
//     }

//     // Phase 2: Create transpose graph
//     std::vector<std::vector<int>> transpose(V);

//     for (int u = 0; u < V; u++) {

//         for (const auto& edge : g.getNeighbors(u)) {

//             int v = edge.to;
//             transpose[v].push_back(u);
//         }
//     }

//     // Phase 3: Second DFS
//     std::fill(visited.begin(), visited.end(), false);

//     SCCResult result;
//     result.componentOf.assign(V, -1);

//     while (!finishOrder.empty()) {

//         int start = finishOrder.back();
//         finishOrder.pop_back();

//         if (visited[start])
//             continue;

//         std::vector<int> component;
//         std::vector<int> st;

//         st.push_back(start);
//         visited[start] = true;

//         while (!st.empty()) {

//             int u = st.back();
//             st.pop_back();

//             component.push_back(u);
//             result.componentOf[u] = result.count;

//             for (int v : transpose[u]) {

//                 if (!visited[v]) {
//                     visited[v] = true;
//                     st.push_back(v);
//                 }
//             }
//         }

//         result.largestSize = std::max(
//             result.largestSize,
//             static_cast<int>(component.size())
//         );

//         result.components.push_back(std::move(component));
//         result.count++;
//     }

//     // Phase 4: Detect sink SCCs and dead-end vertices

// std::vector<bool> hasOutgoing(result.count, false);

// for (int u = 0; u < V; u++) {

//     const auto& neighbors = g.getNeighbors(u);

//     // Individual station with no outgoing roads
//     if (neighbors.empty()) {
//         result.deadEndVertices.push_back(u);
//     }

//     for (const auto& edge : neighbors) {

//         int v = edge.to;

//         int sourceSCC = result.componentOf[u];
//         int destinationSCC = result.componentOf[v];

//         // Edge connecting two different SCCs
//         if (sourceSCC != destinationSCC) {
//             hasOutgoing[sourceSCC] = true;
//         }
//     }
// }

// // Find SCCs with no outgoing connections
// for (int i = 0; i < result.count; i++) {

//     if (!hasOutgoing[i]) {
//         result.sinkComponents.push_back(i);
//     }
// }

//     return result;
// }
// };

// #endif