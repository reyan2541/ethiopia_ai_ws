"""
Question 4: MiniMax Search — Adversarial Traveling Ethiopia (Figure 4)

An adversary joins the Traveling Ethiopia problem.  The agent (MAX) wants
to reach a city with the **best coffee quality**; the adversary (MIN)
tries to steer toward the **worst coffee quality**.

From Figure 4:
  - Addis Ababa is the initial state with the adversary (MIN node).
  - The agent (MAX) and adversary alternate turns.
  - Terminal nodes have coffee quality utility values (1–10).

The MiniMax algorithm explores the entire game tree depth-first,
propagating terminal values upward, to find the best achievable
destination under perfect play from both sides.
"""

import json
import os


DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "data")


def load_game_tree(filename="graph_figure4.json"):
    """Load the adversarial game tree from JSON."""
    path = os.path.join(DATA_DIR, filename)
    with open(path) as f:
        data = json.load(f)
    return data["game_tree"], data["root"]


# ---------------------------------------------------------------------------
# MiniMaxSearcher class
# ---------------------------------------------------------------------------

class MiniMaxSearcher:
    """
    MiniMax search for a two-player zero-sum game.

    • MAX player (agent)     — maximises coffee quality.
    • MIN player (adversary) — minimises coffee quality.

    Both players play optimally.
    """

    def __init__(self, game_tree):
        """
        Parameters
        ----------
        game_tree : dict
            Each key is a node name.  Values contain:
              type        — 'max', 'min', or 'terminal'
              children    — list of child node names (non-terminal only)
              value       — numeric utility (terminal only)
              description — text label (terminal only)
        """
        self.tree = game_tree
        self.nodes_evaluated = 0

    # ---------- core algorithm ----------

    def minimax(self, node, is_maximizing):
        """
        Recursive MiniMax.

        Returns (value, path_to_terminal).
        """
        self.nodes_evaluated += 1
        info = self.tree[node]

        # Base case — leaf / terminal node
        if info["type"] == "terminal":
            return info["value"], [node]

        children = info["children"]

        if is_maximizing:
            best_val = float("-inf")
            best_path = None
            for child in children:
                val, path = self.minimax(child, False)
                if val > best_val:
                    best_val = val
                    best_path = [node] + path
            return best_val, best_path
        else:
            best_val = float("inf")
            best_path = None
            for child in children:
                val, path = self.minimax(child, True)
                if val < best_val:
                    best_val = val
                    best_path = [node] + path
            return best_val, best_path

    def find_best_move(self, root):
        """
        Run MiniMax from *root* and return (best_value, decision_path).
        The root node's type determines if it starts as MAX or MIN.
        """
        self.nodes_evaluated = 0
        root_type = self.tree[root]["type"]
        is_max = (root_type == "max")
        value, path = self.minimax(root, is_maximizing=is_max)
        return value, path

    # ---------- pretty-print the tree ----------

    def print_tree(self, node, depth=0):
        """Recursively print the game tree."""
        indent = "    " * depth
        info = self.tree[node]
        if info["type"] == "terminal":
            desc = info.get("description", "")
            print(f"{indent}🍃 {node} = {info['value']}/10  ({desc})")
        else:
            tag = "MAX" if info["type"] == "max" else "MIN"
            print(f"{indent}[{tag}] {node}")
            for child in info["children"]:
                self.print_tree(child, depth + 1)


# ---------------------------------------------------------------------------
# Demo / Presentation
# ---------------------------------------------------------------------------

def main():
    print("=" * 70)
    print(" QUESTION 4 — MiniMax Search (Adversarial Game, Figure 4)")
    print("=" * 70)
    print()
    print("  Scenario:")
    print("    Agent (MAX)     -> wants the best coffee quality")
    print("    Adversary (MIN) -> wants to prevent good coffee")
    print()

    tree, root = load_game_tree()
    searcher = MiniMaxSearcher(tree)

    # Show the game tree
    print("  Game tree structure:\n")
    searcher.print_tree(root)

    # Run MiniMax
    print(f"\n{'─' * 70}")
    print(f"  Running MiniMax from {root} ({tree[root]['type'].upper()} node)")
    print(f"{'─' * 70}")

    best_val, best_path = searcher.find_best_move(root)

    print(f"  Best achievable coffee quality : {best_val}/10")
    print(f"  Decision path                  : {' -> '.join(best_path)}")
    print(f"  Destination                    : {best_path[-1]}")
    print(f"  Nodes evaluated                : {searcher.nodes_evaluated}")

    # Analysis of each first move
    print(f"\n  Analysis of each initial choice from {root}:\n")
    root_info = tree[root]
    # Root is MIN, so children are MAX nodes
    is_child_max = (root_info["type"] == "min")
    for child in root_info["children"]:
        s = MiniMaxSearcher(tree)
        val, cpath = s.minimax(child, is_maximizing=is_child_max)
        print(f"    {child:16s} -> value = {val}/10  "
              f"(path: {' -> '.join(cpath)})")

    print(f"\n{'=' * 70}")
    print("  Key concepts:")
    print("    • Two-player, zero-sum, perfect-information game")
    print("    • MAX maximises utility; MIN minimises it")
    print("    • Explores entire tree depth-first (time O(b^m))")
    print("    • Both players assumed to play optimally")
    print("    • Adversary at root means MIN chooses first")
    print("=" * 70, "\n")


if __name__ == "__main__":
    main()
