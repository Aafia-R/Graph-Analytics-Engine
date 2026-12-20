# Graph Analytics & Network Optimization Engine

CS 250 Data Structures & Algorithms, Assignment 3 (Fall 2026).

A modular C++17 engine that models a smart-city transit network as a graph and runs
traversal, shortest-path, network-optimisation and dependency analyses on graphs of
up to 100,000 vertices and 2,000,000 edges.

- No raw `new`/`delete`: everything uses `std::vector` and other STL containers.
- Compiles with zero warnings under `-std=c++17 -O2 -Wall -Wextra`.
- Every random graph comes from a seeded `std::mt19937`, so runs are reproducible.

---

## Building

Requires a C++17 compiler (GCC 9+ or Clang 10+) and GNU Make.

```bash
make            # builds ./graph_engine
make test       # builds and runs ./unit_tests
make clean
```

Without `make`, compile directly:

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Iinclude src/main.cpp -o graph_engine
g++ -std=c++17 -O2 -Wall -Wextra -Iinclude src/unit_tests.cpp -o unit_tests
```

On Windows, use MSYS2/MinGW (`mingw32-make`) or WSL. Run the programs **from the
project root** so that the `data/` paths resolve.

---

## CLI usage

```bash
./graph_engine                         # interactive menu
./graph_engine --demo                  # verification demo
./graph_engine --file [path]           # full analysis of a graph file (default data/city_transit.txt)
./graph_engine --maxflow <path> <S> <T>   # max flow + bottleneck edges between S and T
./graph_engine --astar [V]             # Task 3: A* vs Dijkstra, 20 random queries (default V=10000)
./graph_engine --benchmark             # Task 4: full scaling benchmark -> data/benchmark_results.csv
./graph_engine --benchmark-quick       # same, only V <= 10,000
./graph_engine --help
```

Make shortcuts: `make run`, `make demo`, `make astar`, `make benchmark`,
`make benchmark-quick`, `make plots`.

### Interactive menu

```
 1. Verification demo
 2. Load & analyse graph file
 3. Max flow query on loaded graph
 4. A* vs Dijkstra (Task 3)
 5. Full scaling benchmark (Task 4)
 6. Quick scaling benchmark (V <= 10,000)
 7. Large benchmark (V=50k, E=250k)
 0. Exit
```

### Graph file format

```
<V> <E> <isDirected 0/1>
<u> <v> <weight> <capacity>     # repeated E times, 0-indexed vertices
```

`data/city_transit.txt` is the 50-station undirected sample transit network (95 edges).

---

## Repository layout

```
├── Makefile
├── README.md
├── include/
│   ├── Graph.hpp          # Module A: graph, BFS + bipartite, file loader,
│   │                      #           adjacency-matrix conversion, seeded generators
│   ├── ShortestPath.hpp   # Module B: Dijkstra, Bellman-Ford, A*, path reconstruction
│   ├── NetworkOpt.hpp     # Module C: DSU, Kruskal MST, Edmonds-Karp + min cut
│   └── DagAnalytics.hpp   # Module D: Kahn topological sort, cycle check, Kosaraju SCC
├── src/
│   ├── main.cpp           # CLI menu and automated benchmark runner
│   └── unit_tests.cpp     # edge-case tests (cycles, disconnected, empty, invalid input)
├── data/
│   ├── city_transit.txt         # 50-node weighted transit dataset
│   ├── benchmark_results.csv    # Task 4 timings (std::chrono)
│   └── astar_vs_dijkstra.csv    # Task 3 per-query results
└── report/
    ├── plot_benchmarks.py       # plots benchmark_results.csv against Big-O curves
    └── plots/                   # generated PNGs
```

---

## Modules

| Module | Algorithm | Complexity |
|---|---|---|
| A | BFS shortest hops + bipartite check | O(V + E) |
| A | Adjacency list → matrix (for dense graphs, E > V²/4) | O(V² + E) |
| B | Dijkstra (binary min-heap, lazy deletion) | O((V + E) log V) |
| B | Bellman-Ford + negative-cycle detection | O(V · E) |
| B | A* with Euclidean heuristic | O((V + E) log V) worst case |
| C | DSU (path compression + union by rank) | ≈ O(α(n)) per operation |
| C | Kruskal MST | O(E log E) |
| C | Edmonds-Karp max flow + min cut | O(V · E²) |
| D | Kahn topological sort / cycle detection | O(V + E) |
| D | Kosaraju SCC (iterative DFS) + dead-end/trap detection | O(V + E) |

### Task 1: Edmonds-Karp max flow
Builds a residual graph with paired forward and reverse edges and augments along
BFS shortest paths. After the last BFS fails, the original edges that go from reachable
to unreachable vertices form the **minimum cut** (the bottleneck roads). Their total
capacity always equals the max flow, and the program prints this check.

### Task 2: Kosaraju SCC
Two iterative DFS passes, so there is no recursion-depth limit at 100k vertices. The
program reports the SCC count, the size of the largest strongly connected core,
dead-end stations (no outgoing road), and **trap regions** (sink SCCs that a vehicle
cannot leave once it enters).

### Task 3: A* vs Dijkstra
`--astar` builds a road-like geometric graph (jittered grid with local links and
diagonal shortcuts). Every edge weight is at least the straight-line length, so the
Euclidean heuristic is admissible. For 20 seeded random (S, T) queries, it compares A*
with an early-exit Dijkstra by **popped priority-queue states** and **runtime in µs**
(best of 3 runs), and checks that both return the same optimal distance. On V=10,000,
A* pops about 2.5× fewer states and runs about 2× faster.

### Task 4: Scaling benchmark
`--benchmark` runs every algorithm on V = {1,000; 5,000; 10,000; 50,000; 100,000} with
sparse (E = 3V) and dense (E = 20V) graphs and writes
`Algorithm,Vertices,Edges,Topology,Time_ms,Complexity` rows to
`data/benchmark_results.csv`. Then run:

```bash
python report/plot_benchmarks.py     # needs matplotlib
```

This draws each algorithm's measured runtime next to its theoretical bound, scaled by
a least-squares constant, and saves the plots to `report/plots/`.

---

## Testing

`make test` runs 22 test groups (162 checks) across all four modules, including:
cycles and self-loops, disconnected graphs, edgeless and single-vertex graphs, invalid
vertices, malformed, empty and missing input files, negative edges and unreachable
negative cycles, spanning forests, parallel edges, zero-flow networks, A*/Dijkstra
agreement, and 100,000-vertex graphs.

---

## Team member contributions

_To be added._
