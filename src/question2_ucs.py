"""
Question 2: Uniform Cost Search on the Traveling Ethiopia Graph (Figure 2)

2.1 — Converts Figure 2 (weighted graph) into a dictionary data structure.
2.2 — UCS from "Addis Ababa" to "Lalibela".
2.3 — Multi-goal UCS that visits all specified goal states while
      preserving the local optimum (greedy nearest-goal strategy).
"""

import json
import os
import heapq


DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


# ---------------------------------------------------------------------------
# 2.1  Load weighted graph into a dictionary
# ---------------------------------------------------------------------------

def load_weighted_graph(filename="graph_figure2.json"):
    """
    Load the weighted adjacency-list from JSON.

    Returns dict[str, dict[str, int]]
        graph[city_a][city_b] = cost
    """
    path = os.path.join(DATA_DIR, filename)
    with open(path) as f:
        data = json.load(f)
    print("Loaded weighted graph with", len(data["nodes"]), "cities:")
    for city in data["nodes"]:
        neighbors = data["edges"].get(city, {})
        parts = [f"{nb}({cost})" for nb, cost in neighbors.items()]
        print(f"  {city:20s} -> {', '.join(parts)}")
    return data["edges"]


# ---------------------------------------------------------------------------
# 2.2 & 2.3  UniformCostSearcher class
# ---------------------------------------------------------------------------

class UniformCostSearcher:
    """
    Uniform Cost Search on a weighted graph.

    The frontier is a **priority queue** (min-heap) ordered by g(n),
    the cumulative path cost from the start.
    """

    def __init__(self, graph):
        self.graph = graph          # dict[str, dict[str, int]]

    # ---------- 2.2  Single-goal UCS ----------

    def ucs(self, start, goal):
        """
        Find the optimal (cheapest) path from *start* to *goal*.

        Returns (path, cost)  or  (None, inf).
        """
        # priority queue entries: (cost, tiebreaker, city, path)
        counter = 0
        frontier = [(0, counter, start, [start])]
        visited = set()

        while frontier:
            cost, _, current, path = heapq.heappop(frontier)

            if current == goal:
                return path, cost

            if current in visited:
                continue
            visited.add(current)

            for neighbor, edge_cost in self.graph.get(current, {}).items():
                if neighbor not in visited:
                    counter += 1
                    heapq.heappush(frontier,
                                   (cost + edge_cost, counter, neighbor, path + [neighbor]))

        return None, float("inf")

    # ---------- 2.3  Multi-goal UCS (greedy nearest-first) ----------

    def multi_goal_ucs(self, start, goals):
        """
        Visit every city in *goals* starting from *start*.

        Strategy — **locally optimal**: from the current position always
        travel to the nearest unvisited goal via UCS, then repeat.

        Returns (full_path, total_cost).
        """
        remaining = set(goals)
        full_path = [start]
        total_cost = 0
        current = start

        step = 0
        while remaining:
            step += 1
            # find the nearest remaining goal
            best_goal, best_path, best_cost = None, None, float("inf")
            for g in remaining:
                p, c = self.ucs(current, g)
                if p and c < best_cost:
                    best_goal, best_path, best_cost = g, p, c

            if best_goal is None:
                print(f"  [!] Cannot reach remaining goals {remaining}")
                break

            full_path.extend(best_path[1:])   # skip duplicate current city
            total_cost += best_cost
            remaining.remove(best_goal)

            print(f"  Step {step}: {current} -> {best_goal}  "
                  f"(cost {best_cost}, subtotal {total_cost})")
            current = best_goal

        return full_path, total_cost


# ---------------------------------------------------------------------------
# Demo / Presentation
# ---------------------------------------------------------------------------

def main():
    print("=" * 70)
    print(" QUESTION 2 — Uniform Cost Search (Figure 2)")
    print("=" * 70)

    # 2.1  Load weighted graph
    print("\n[2.1] Weighted graph (adjacency list with costs):\n")
    graph = load_weighted_graph()
    searcher = UniformCostSearcher(graph)

    # 2.2  Addis Ababa -> Lalibela
    print(f"\n{'─' * 70}")
    print("  [2.2] UCS: Addis Ababa -> Lalibela")
    print(f"{'─' * 70}")
    path, cost = searcher.ucs("Addis Ababa", "Lalibela")
    if path:
        print(f"  Path : {' -> '.join(path)}")
        print(f"  Cost : {cost}")
    else:
        print("  No path found!")

    # 2.3  Multi-goal tour
    print(f"\n{'─' * 70}")
    print("  [2.3] Multi-Goal UCS Tour")
    print(f"{'─' * 70}")
    goals = ["Axum", "Gondar", "Lalibela", "Babile",
             "Jimma", "Bale", "Sof Oumer", "Arba Minch"]
    print(f"  Start : Addis Ababa")
    print(f"  Goals : {', '.join(goals)}\n")

    full_path, total = searcher.multi_goal_ucs("Addis Ababa", goals)

    print(f"\n  Full route : {' -> '.join(full_path)}")
    print(f"  Total cost : {total}")

    print(f"\n{'=' * 70}")
    print("  Key concepts:")
    print("    • UCS uses a priority queue (min-heap) ordered by path cost g(n)")
    print("    • Guarantees optimal path when all edge costs >= 0")
    print("    • Multi-goal: greedy nearest-first preserves local optimum")
    print("=" * 70, "\n")


if __name__ == "__main__":
    main()
