#!/usr/bin/env python3
"""
Question 5.3 — Mission Report (standalone, no ROS/Gazebo needed)

Verifies the BFS planner works correctly by computing paths between
various city pairs from the Figure 5 graph and printing a detailed report.

Usage:
    python3 mission_report.py
    python3 mission_report.py --start "Addis Ababa" --goal "Kebri Dehar"
"""

import argparse
import json
import os
from collections import deque


DATA_FILE = os.path.join(
    os.path.dirname(os.path.abspath(__file__)),
    "..", "data", "graph_figure5.json"
)


# ─────────────────────────────────────────────────────────────────────────────
# BFS (same logic as navigator.py — duplicated here for standalone use)
# ─────────────────────────────────────────────────────────────────────────────

def bfs(graph: dict, start: str, goal: str) -> list[str] | None:
    """BFS shortest-hop path. Returns path list or None."""
    if start == goal:
        return [start]
    frontier: deque = deque([(start, [start])])
    visited:  set   = set()
    while frontier:
        current, path = frontier.popleft()
        if current in visited:
            continue
        visited.add(current)
        for nb in graph.get(current, []):
            if nb == goal:
                return path + [nb]
            if nb not in visited:
                frontier.append((nb, path + [nb]))
    return None


# ─────────────────────────────────────────────────────────────────────────────
# Report
# ─────────────────────────────────────────────────────────────────────────────

def print_report(graph: dict, coords: dict, missions: list[tuple[str, str]]) -> None:
    sep = "─" * 64

    print()
    print("=" * 64)
    print("  QUESTION 5.3 — BFS Navigator Mission Report")
    print("  (Traveling Ethiopia — Relaxed Graph, Figure 5)")
    print("=" * 64)

    print(f"\n  Graph size:  {len(graph)} cities,  ", end="")
    nr = sum(len(v) for v in graph.values()) // 2
    print(f"{nr} road connections")

    print(f"\n  Cities in Figure 5:\n")
    for i, city in enumerate(sorted(graph.keys()), 1):
        neighbours = graph.get(city, [])
        print(f"    {i:>2}. {city:<22} → {neighbours}")

    print(f"\n{sep}")
    print("  BFS PATH PLANNING RESULTS")
    print(sep)

    for start, goal in missions:
        path = bfs(graph, start, goal)
        print(f"\n  Mission : {start}  →  {goal}")
        if path:
            print(f"  Hops    : {len(path) - 1}")
            print(f"  Path    : {' → '.join(path)}")
            # Compute Gazebo distance
            total_m = 0.0
            for i in range(len(path) - 1):
                ca, cb = path[i], path[i+1]
                if ca in coords and cb in coords:
                    ax =  coords[ca]["x"] * 20.0
                    ay = -coords[ca]["y"] * 20.0
                    bx =  coords[cb]["x"] * 20.0
                    by = -coords[cb]["y"] * 20.0
                    total_m += ((bx-ax)**2 + (by-ay)**2) ** 0.5
            print(f"  Gazebo  : ~{total_m:.1f} m total travel distance")
        else:
            print(f"  Result  : NO PATH FOUND")

    print(f"\n{sep}")
    print("  BFS guarantees the shortest path by number of hops.")
    print("  This is an uninformed (blind) search — no heuristic used.")
    print(sep)
    print()


def main():
    parser = argparse.ArgumentParser(description="Q5.3 BFS Mission Report")
    parser.add_argument("--start", default=None)
    parser.add_argument("--goal",  default=None)
    args = parser.parse_args()

    with open(DATA_FILE) as f:
        data = json.load(f)
    graph  = data["edges"]
    coords = data["coordinates"]

    if args.start and args.goal:
        missions = [(args.start, args.goal)]
    else:
        # Default demo missions
        missions = [
            ("Addis Ababa", "Harar"),
            ("Addis Ababa", "Arba Minch"),
            ("Addis Ababa", "Gode"),
            ("Addis Ababa", "Gambella"),
            ("Addis Ababa", "Dilla"),
            ("Addis Ababa", "Jijiga"),
        ]

    print_report(graph, coords, missions)


if __name__ == "__main__":
    main()
