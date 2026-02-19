"""
Question 3: A* Search on the Traveling Ethiopia Graph (Figure 3)

Uses the heuristic h(n) (estimated cost to Moyale) together with
the backward cost g(n) to find the optimal path from "Addis Ababa"
to "Moyale"  via  f(n) = g(n) + h(n).
"""

import json
import os
import heapq


DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def load_graph_with_heuristics(filename="graph_figure3.json"):
    """Load weighted graph AND heuristic values from JSON."""
    path = os.path.join(DATA_DIR, filename)
    with open(path) as f:
        data = json.load(f)
    return data["edges"], data["heuristics"]


# ---------------------------------------------------------------------------
# AStarSearcher class
# ---------------------------------------------------------------------------

class AStarSearcher:
    """
    A* Search on a weighted graph with an admissible heuristic.

    f(n) = g(n) + h(n)
      g(n) — actual cost from start to n
      h(n) — heuristic estimate from n to goal (must never overestimate)
      f(n) — estimated total cost of the cheapest path through n
    """

    def __init__(self, graph, heuristics):
        """
        Parameters
        ----------
        graph : dict[str, dict[str, int]]
            Weighted adjacency list.
        heuristics : dict[str, int]
            h(n) values for every node (w.r.t. a specific goal).
        """
        self.graph = graph
        self.heuristics = heuristics

    def search(self, start, goal):
        """
        Run A* from *start* to *goal*.

        Returns (path, g_cost, nodes_expanded)  or  (None, inf, n).
        """
        h0 = self.heuristics.get(start, 0)
        counter = 0
        # frontier: (f, counter, g, city, path)
        frontier = [(h0, counter, 0, start, [start])]
        best_g = {start: 0}
        visited = set()
        expanded = 0

        while frontier:
            f, _, g, current, path = heapq.heappop(frontier)

            if current == goal:
                return path, g, expanded

            if current in visited:
                continue
            visited.add(current)
            expanded += 1

            for neighbor, edge_cost in self.graph.get(current, {}).items():
                new_g = g + edge_cost
                if new_g < best_g.get(neighbor, float("inf")):
                    best_g[neighbor] = new_g
                    h = self.heuristics.get(neighbor, 0)
                    counter += 1
                    heapq.heappush(frontier,
                                   (new_g + h, counter, new_g, neighbor, path + [neighbor]))

        return None, float("inf"), expanded


# ---------------------------------------------------------------------------
# Demo / Presentation
# ---------------------------------------------------------------------------

def main():
    print("=" * 70)
    print(" QUESTION 3 — A* Search Algorithm (Figure 3)")
    print("=" * 70)

    edges, heuristics = load_graph_with_heuristics()
    searcher = AStarSearcher(edges, heuristics)

    # Show heuristic table
    print("\n  Heuristic values h(n) — estimated distance to Moyale:\n")
    for city in sorted(heuristics, key=heuristics.get, reverse=True):
        print(f"    h({city:20s}) = {heuristics[city]:3d}")

    # A* : Addis Ababa -> Moyale
    print(f"\n{'─' * 70}")
    print("  A* Search: Addis Ababa  →  Moyale")
    print(f"{'─' * 70}")

    path, cost, expanded = searcher.search("Addis Ababa", "Moyale")

    if path:
        print(f"  Path           : {' -> '.join(path)}")
        print(f"  Total cost g   : {cost}")
        print(f"  Nodes expanded : {expanded}")
    else:
        print("  No path found!")

    # Trace f(n) along the found path
    if path:
        print(f"\n  Step-by-step f(n) = g(n) + h(n) along the optimal path:\n")
        g = 0
        prev = None
        for city in path:
            h = heuristics.get(city, 0)
            if prev:
                g += edges[prev][city]
            print(f"    {city:20s}  g={g:4d}  h={h:3d}  f={g + h:4d}")
            prev = city

    print(f"\n{'=' * 70}")
    print("  Key concepts:")
    print("    • f(n) = g(n) + h(n)")
    print("    • Optimal when h(n) is admissible (never overestimates)")
    print("    • More efficient than UCS thanks to heuristic guidance")
    print("=" * 70, "\n")


if __name__ == "__main__":
    main()
