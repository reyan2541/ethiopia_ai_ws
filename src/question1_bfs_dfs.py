"""
Question 1: BFS and DFS Search on the Traveling Ethiopia Graph (Figure 1)

1.1 — Converts the state-space graph into an adjacency-list data structure.
1.2 — Implements a class that accepts the graph, initial state, goal state,
      and a search strategy ('bfs' or 'dfs') and returns the solution path.
"""

import json
import os
from collections import deque


# ---------------------------------------------------------------------------
# 1.1  Convert the graph into a manageable data structure
# ---------------------------------------------------------------------------
# We use a Python dictionary (adjacency list).
# For BFS the frontier is a Queue (collections.deque, FIFO).
# For DFS the frontier is a Stack (Python list, LIFO).
# ---------------------------------------------------------------------------

DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def load_graph(filename="graph_figure1.json"):
    """Load the unweighted adjacency-list graph from JSON."""
    path = os.path.join(DATA_DIR, filename)
    with open(path) as f:
        data = json.load(f)
    print("Loaded graph with", len(data["nodes"]), "cities:")
    for city in data["nodes"]:
        neighbors = data["edges"].get(city, [])
        print(f"  {city:20s} -> {neighbors}")
    return data["edges"]


# ---------------------------------------------------------------------------
# 1.2  GraphSearcher class — BFS & DFS
# ---------------------------------------------------------------------------

class GraphSearcher:
    """
    Searches a state-space graph using BFS or DFS.

    Parameters
    ----------
    graph : dict[str, list[str]]
        Adjacency list  {city: [neighbor, …]}
    initial_state : str
        Starting city.
    goal_state : str
        Target city.
    """

    def __init__(self, graph, initial_state, goal_state):
        self.graph = graph
        self.initial_state = initial_state
        self.goal_state = goal_state

    # ----- public entry point -----

    def search(self, strategy):
        """
        Run the requested strategy and return the solution path.

        Parameters
        ----------
        strategy : str   'bfs' or 'dfs'

        Returns
        -------
        list[str] | None
            The path from initial_state to goal_state, or None if unreachable.
        """
        strategy = strategy.strip().lower()
        if strategy == "bfs":
            return self._bfs()
        elif strategy == "dfs":
            return self._dfs()
        else:
            raise ValueError(f"Unknown strategy '{strategy}'. Use 'bfs' or 'dfs'.")

    # ----- BFS (Queue / FIFO) -----

    def _bfs(self):
        """Breadth-First Search using a FIFO queue."""
        frontier = deque()                       # <-- Queue
        frontier.append((self.initial_state, [self.initial_state]))
        visited = set()

        while frontier:
            current, path = frontier.popleft()   # FIFO

            if current == self.goal_state:
                return path

            if current in visited:
                continue
            visited.add(current)

            for neighbor in self.graph.get(current, []):
                if neighbor not in visited:
                    frontier.append((neighbor, path + [neighbor]))

        return None   # no path

    # ----- DFS (Stack / LIFO) -----

    def _dfs(self):
        """Depth-First Search using a LIFO stack."""
        frontier = []                            # <-- Stack
        frontier.append((self.initial_state, [self.initial_state]))
        visited = set()

        while frontier:
            current, path = frontier.pop()       # LIFO

            if current == self.goal_state:
                return path

            if current in visited:
                continue
            visited.add(current)

            # push in reverse so that the first neighbor is explored first
            for neighbor in reversed(self.graph.get(current, [])):
                if neighbor not in visited:
                    frontier.append((neighbor, path + [neighbor]))

        return None   # no path


# ---------------------------------------------------------------------------
# Demo / Presentation
# ---------------------------------------------------------------------------

def _print_result(label, path):
    if path:
        print(f"  {label} path : {' -> '.join(path)}")
        print(f"  {label} depth: {len(path) - 1} edges")
    else:
        print(f"  {label}: No path found")


def main():
    print("=" * 70)
    print(" QUESTION 1 — BFS & DFS on the Traveling Ethiopia Graph (Figure 1)")
    print("=" * 70)

    # 1.1 — Load and display the graph
    print("\n[1.1] State-space graph (adjacency list):\n")
    graph = load_graph()

    # 1.2 — Search examples
    test_cases = [
        ("Addis Ababa", "Axum"),
        ("Addis Ababa", "Moyale"),
        ("Addis Ababa", "Lalibela"),
        ("Addis Ababa", "Harar"),
    ]

    for start, goal in test_cases:
        print(f"\n{'─' * 70}")
        print(f"  Search: {start}  →  {goal}")
        print(f"{'─' * 70}")
        searcher = GraphSearcher(graph, start, goal)

        bfs_path = searcher.search("bfs")
        dfs_path = searcher.search("dfs")

        _print_result("BFS", bfs_path)
        _print_result("DFS", dfs_path)

    print(f"\n{'=' * 70}")
    print("  Key observations:")
    print("    • BFS uses a Queue  (FIFO) — guarantees shortest path by edges")
    print("    • DFS uses a Stack  (LIFO) — may find a longer path")
    print("=" * 70, "\n")


if __name__ == "__main__":
    main()
