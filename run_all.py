#!/usr/bin/env python3
"""
run_all.py — Execute Questions 1–4 in sequence.

Usage:
    python3 run_all.py
"""

import subprocess
import sys
import os

SCRIPTS = [
    ("Question 1 — BFS & DFS",          "src/question1_bfs_dfs.py"),
    ("Question 2 — Uniform Cost Search", "src/question2_ucs.py"),
    ("Question 3 — A* Search",           "src/question3_astar.py"),
    ("Question 4 — MiniMax Search",      "src/question4_minimax.py"),
]

ROOT = os.path.dirname(os.path.abspath(__file__))


def main():
    print("\n" + "█" * 65)
    print("  TRAVELING ETHIOPIA — AI SEARCH ALGORITHMS  (Q1 – Q4)")
    print("█" * 65 + "\n")

    for title, script in SCRIPTS:
        full = os.path.join(ROOT, script)
        print(f"\n{'▓' * 65}")
        print(f"  {title}")
        print(f"{'▓' * 65}\n")
        result = subprocess.run([sys.executable, full], cwd=ROOT)
        if result.returncode != 0:
            print(f"  ⚠  {script} exited with code {result.returncode}")

    print("\n" + "█" * 65)
    print("  ALL DONE — Questions 1–4 completed successfully")
    print("█" * 65 + "\n")


if __name__ == "__main__":
    main()
