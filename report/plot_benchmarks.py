"""Plot data/benchmark_results.csv against theoretical Big-O curves (Task 4).

Usage (from the project root):
    python report/plot_benchmarks.py [path/to/benchmark_results.csv]

Writes one PNG per algorithm plus an overview to report/plots/.
Needs only matplotlib (pip install matplotlib).

For every algorithm and topology, the theoretical bound f(V, E) is scaled by
the least-squares constant c = sum(t*f) / sum(f*f), so the dashed line shows
the shape the measured times should follow if the Big-O bound is tight.
"""

import csv
import math
import os
import sys
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CSV_PATH = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "data", "benchmark_results.csv")
OUT_DIR = os.path.join(ROOT, "report", "plots")

THEORY = {
    "O(V+E)": lambda v, e: v + e,
    "O((V+E)logV)": lambda v, e: (v + e) * math.log2(v),
    "O(ElogE)": lambda v, e: e * math.log2(e),
    "O(VE)": lambda v, e: v * e,
    "O(VE^2)": lambda v, e: v * e * e,
}

COLORS = {"Sparse": "#2b6cb0", "Dense": "#c05621"}


def load(path):
    rows = defaultdict(lambda: defaultdict(list))
    complexity = {}
    with open(path, newline="") as fh:
        for r in csv.DictReader(fh):
            algo = r["Algorithm"]
            rows[algo][r["Topology"]].append((int(r["Vertices"]), int(r["Edges"]), float(r["Time_ms"])))
            complexity[algo] = r["Complexity"]
    return rows, complexity


def fitted(points, f):
    fs = [f(v, e) for v, e, _ in points]
    ts = [t for _, _, t in points]
    denom = sum(x * x for x in fs)
    c = sum(t * x for t, x in zip(ts, fs)) / denom if denom else 0.0
    return [c * x for x in fs]


def plot_algorithm(algo, data, big_o):
    f = THEORY.get(big_o)
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for topo in ("Sparse", "Dense"):
        pts = sorted(data.get(topo, []))
        if not pts:
            continue
        vs = [p[0] for p in pts]
        ax.plot(vs, [p[2] for p in pts], "o-", color=COLORS[topo],
                label=f"{topo} (E={'3V' if topo == 'Sparse' else '20V'}) measured")
        if f:
            ax.plot(vs, fitted(pts, f), "--", color=COLORS[topo], alpha=0.6,
                    label=f"{topo} c*{big_o}")
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlabel("Vertices V (log scale)")
    ax.set_ylabel("Runtime (ms, log scale)")
    ax.set_title(f"{algo} - measured vs {big_o}")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    out = os.path.join(OUT_DIR, f"{algo}.png")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def plot_overview(rows):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5), sharey=True)
    for ax, topo in zip(axes, ("Sparse", "Dense")):
        for algo, data in sorted(rows.items()):
            pts = sorted(data.get(topo, []))
            if pts:
                ax.plot([p[0] for p in pts], [p[2] for p in pts], "o-", label=algo)
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_title(f"{topo} graphs (E = {'3V' if topo == 'Sparse' else '20V'})")
        ax.set_xlabel("Vertices V")
        ax.grid(True, which="both", alpha=0.3)
    axes[0].set_ylabel("Runtime (ms)")
    axes[1].legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    out = os.path.join(OUT_DIR, "overview.png")
    fig.savefig(out, dpi=150)
    plt.close(fig)
    return out


def main():
    if not os.path.exists(CSV_PATH):
        sys.exit(f"{CSV_PATH} not found - run './graph_engine --benchmark' first.")
    os.makedirs(OUT_DIR, exist_ok=True)
    rows, complexity = load(CSV_PATH)
    for algo, data in rows.items():
        print("wrote", plot_algorithm(algo, data, complexity[algo]))
    print("wrote", plot_overview(rows))


if __name__ == "__main__":
    main()
