#!/usr/bin/env python3
"""
Question 5 — City Label Publisher

Publishes floating TEXT markers above every city in the Gazebo world
so city names appear as yellow text in the 3D scene.

Run this AFTER Gazebo is already running:
    python3 label_publisher.py

How it works:
  Gazebo exposes a /marker topic (gz.msgs.Marker).
  Markers with type=TEXT render as floating 3D text in the scene.
  Each city gets a permanent label 8 m above its pillar.

Legend printed to terminal:
  🔵 Blue pillar   = Start city (Addis Ababa)
  🟡 Gold pillar   = Goal city
  🔴 Red pillar    = Other city
  🟡 Yellow road   = Route covered by robot (appears live during navigation)
"""

import json
import math
import os
import subprocess
import time

SCALE      = 20.0
LABEL_Z    = 8.0      # metres above ground for city name label
FONT_SCALE = 1.8      # text size

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_FILE  = os.path.join(SCRIPT_DIR, "..", "data", "graph_figure5.json")


def _gz_publish(req_str: str, idx: int) -> bool:
    """Publish one gz.msgs.Marker to /marker topic via gz topic command."""
    result = subprocess.run(
        [
            "gz", "topic",
            "-t", "/marker",
            "-m", "gz.msgs.Marker",
            "-p", req_str,
        ],
        capture_output=True,
        text=True,
        timeout=5,
    )
    ok = result.returncode == 0
    if not ok:
        print(f"  [warn] Marker {idx} failed: {result.stderr.strip()[:80]}")
    return ok


def publish_city_labels(coords: dict, start_city: str, goal_city: str) -> None:
    """
    Publish a TEXT marker for every city.

    gz.msgs.Marker proto fields used:
      action : ADD_MODIFY (0)
      id     : unique integer per marker
      type   : TEXT (8)
      text   : city name string
      pose   : world position of the label
      scale  : font size (x = scale)
    """
    print(f"\n  Publishing {len(coords)} city name labels …")

    for idx, (city, co) in enumerate(coords.items()):
        gx =  co["x"] * SCALE
        gy = -co["y"] * SCALE   # Y-flipped to match world_builder.py

        # Colour: white for start, yellow for goal, light-grey for others
        if city == start_city:
            colour = "r: 0.4 g: 0.8 b: 1.0 a: 1.0"   # light blue
        elif city == goal_city:
            colour = "r: 1.0 g: 0.9 b: 0.0 a: 1.0"   # gold
        else:
            colour = "r: 1.0 g: 1.0 b: 1.0 a: 1.0"   # white

        req = (
            f"action: ADD_MODIFY "
            f"id: {idx + 1} "
            f"ns: \"city_labels\" "
            f"type: TEXT "
            f"lifetime {{sec: 0 nsec: 0}} "
            f"pose {{"
            f"  position {{x: {gx:.3f} y: {gy:.3f} z: {LABEL_Z:.1f}}} "
            f"  orientation {{w: 1.0 x: 0.0 y: 0.0 z: 0.0}} "
            f"}} "
            f"scale {{x: {FONT_SCALE} y: {FONT_SCALE} z: {FONT_SCALE}}} "
            f"material {{"
            f"  ambient {{{colour}}} "
            f"  diffuse {{{colour}}} "
            f"}} "
            f"text: \"{city}\""
        )

        ok = _gz_publish(req, idx + 1)
        marker = "✓" if ok else "✗"
        print(f"  {marker}  [{idx+1:>2}] {city}")
        time.sleep(0.05)   # small delay to not flood the transport

    print("  Done.\n")


def main():
    with open(DATA_FILE) as f:
        data = json.load(f)

    coords     = data["coordinates"]
    start_city = "Addis Ababa"
    goal_city  = "Harar"     # change to match your mission

    print("=" * 56)
    print("  Ethiopia City Label Publisher")
    print(f"  Start  : {start_city}  (light-blue text)")
    print(f"  Goal   : {goal_city}  (gold text)")
    print(f"  Others : white text")
    print(f"  Height : {LABEL_Z} m above ground")
    print("=" * 56)

    # Wait a moment in case Gazebo is still starting up
    print("  Waiting 2 s for Gazebo to be ready …")
    time.sleep(2.0)

    publish_city_labels(coords, start_city, goal_city)

    print("  City labels published.")
    print("  If labels are not visible: press 'M' in Gazebo to toggle Markers.")
    print("  Or use: gz topic -l | grep marker  (to verify topic is active)")


if __name__ == "__main__":
    main()
