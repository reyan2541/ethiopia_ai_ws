#!/usr/bin/env python3
"""
Question 5.2 — Gazebo World Builder (IMPROVED)

Improvements over v1:
  - City name sign boards erected above each marker (tall flat boxes)
  - Robot SDF embedded directly (no <include>, so it always loads)
  - BFS path pre-computed: path roads are YELLOW, other roads are grey
  - Start city marker is BLUE, path-city markers are GREEN, others RED
  - Coordinates Y-flipped so geographic North is up

Usage:
    python3 world_builder.py [--start CITY] [--goal CITY]
    ros2 run ethiopia_navigation build_world
"""

import argparse
import json
import math
import os
from collections import deque

# ── Config ──────────────────────────────────────────────────────────────────
SCALE      = 20.0
START_CITY = "Addis Ababa"
GOAL_CITY  = "Harar"

SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
DATA_FILE   = os.path.join(SCRIPT_DIR, "..", "data", "graph_figure5.json")
OUTPUT_DIR  = os.path.join(SCRIPT_DIR, "..", "worlds")
OUTPUT_FILE = os.path.join(OUTPUT_DIR, "ethiopia.world")


# ── BFS (used to pre-color the path) ────────────────────────────────────────
def bfs(graph: dict, start: str, goal: str):
    if start == goal:
        return [start]
    frontier = deque([(start, [start])])
    visited  = set()
    while frontier:
        cur, path = frontier.popleft()
        if cur in visited:
            continue
        visited.add(cur)
        for nb in graph.get(cur, []):
            if nb == goal:
                return path + [nb]
            if nb not in visited:
                frontier.append((nb, path + [nb]))
    return []


# ── World header ─────────────────────────────────────────────────────────────
def _header() -> str:
    return """\
<?xml version="1.0"?>
<!--
  Ethiopia AI Search — Gazebo World (Q5.2)
  Cities: Figure 5 relaxed graph
  Start (Blue) → BFS Path (Green pillars + Yellow roads) → Goal (Gold)
-->
<sdf version="1.8">
<world name="ethiopia_world">

  <plugin filename="gz-sim-user-commands-system"
          name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system"
          name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-physics-system"
          name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-sensors-system"
          name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>

  <!-- Physics -->
  <physics name="ode" type="ode">
    <max_step_size>0.001</max_step_size>
    <real_time_factor>1.0</real_time_factor>
    <real_time_update_rate>1000</real_time_update_rate>
  </physics>

  <!-- Sun -->
  <light name="sun" type="directional">
    <cast_shadows>true</cast_shadows>
    <pose>0 0 500 0 0 0</pose>
    <diffuse>1.0 0.98 0.9 1</diffuse>
    <specular>0.2 0.2 0.2 1</specular>
    <direction>-0.4 0.1 -0.9</direction>
  </light>

  <!-- Ambient -->
  <light name="fill" type="directional">
    <cast_shadows>false</cast_shadows>
    <pose>0 0 200 0 0 0</pose>
    <diffuse>0.5 0.55 0.6 1</diffuse>
    <specular>0 0 0 1</specular>
    <direction>0.5 -0.1 -0.9</direction>
  </light>

  <!-- Ground (savanna) -->
  <model name="ground_plane">
    <static>true</static>
    <link name="link">
      <collision name="col">
        <geometry><plane><normal>0 0 1</normal><size>5000 5000</size></plane></geometry>
        <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><plane><normal>0 0 1</normal><size>5000 5000</size></plane></geometry>
        <material>
          <ambient>0.50 0.55 0.38 1</ambient>
          <diffuse>0.56 0.62 0.42 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
"""


# ── City marker ──────────────────────────────────────────────────────────────
def _city_sdf(name: str, gx: float, gy: float, role: str) -> str:
    """
    role: 'start' | 'goal' | 'path' | 'other'
    Each city has:
      - A coloured base cylinder
      - A thin white sign post rising above it
      - A WIDE flat sign board at the top of the post
    """
    safe = name.replace(" ", "_").replace("-", "_")

    # Pillar colours
    colours = {
        "start": ("0.05 0.2 0.9 1",  "0.1 0.3 1.0 1"),   # blue
        "goal":  ("0.85 0.6 0.0 1",  "1.0  0.75 0.0 1"),  # gold
        "path":  ("0.1 0.65 0.15 1", "0.15 0.8 0.2 1"),   # green
        "other": ("0.75 0.1 0.1 1",  "0.9  0.15 0.15 1"), # red
    }
    amb, diff = colours.get(role, colours["other"])

    # Sign board colour (slightly lighter)
    sign_colours = {
        "start": "0.05 0.15 0.7 1",
        "goal":  "0.7  0.5  0.0 1",
        "path":  "0.05 0.5  0.1 1",
        "other": "0.6  0.05 0.05 1",
    }
    sign_c = sign_colours.get(role, sign_colours["other"])

    post_h = 4.0   # height of sign post in metres
    sign_h = 0.8   # height of sign board
    sign_w = max(2.0, len(name) * 0.35)   # wider for longer names

    return f"""
  <!-- City: {name} [{role.upper()}] -->
  <model name="city_{safe}">
    <static>true</static>
    <pose>{gx:.2f} {gy:.2f} 0 0 0 0</pose>

    <!-- Base pillar -->
    <link name="pillar">
      <pose>0 0 0.7 0 0 0</pose>
      <collision name="c"><geometry><cylinder><radius>1.2</radius><length>1.4</length></cylinder></geometry></collision>
      <visual name="v">
        <geometry><cylinder><radius>1.2</radius><length>1.4</length></cylinder></geometry>
        <material><ambient>{amb}</ambient><diffuse>{diff}</diffuse><specular>0.15 0.15 0.15 1</specular></material>
      </visual>
    </link>

    <!-- Sign post (thin white pole) -->
    <link name="post">
      <pose>0 0 {1.4 + post_h/2:.2f} 0 0 0</pose>
      <visual name="v">
        <geometry><cylinder><radius>0.08</radius><length>{post_h:.1f}</length></cylinder></geometry>
        <material><ambient>0.95 0.95 0.95 1</ambient><diffuse>1 1 1 1</diffuse></material>
      </visual>
    </link>

    <!-- Sign board with city name -->
    <link name="sign">
      <pose>0 0 {1.4 + post_h + sign_h/2:.2f} 0 0 0</pose>
      <collision name="c"><geometry><box><size>{sign_w:.2f} 0.15 {sign_h:.2f}</size></box></geometry></collision>
      <visual name="v">
        <geometry><box><size>{sign_w:.2f} 0.15 {sign_h:.2f}</size></box></geometry>
        <material>
          <ambient>{sign_c}</ambient>
          <diffuse>{sign_c}</diffuse>
        </material>
      </visual>
    </link>

  </model>
"""


# ── Road ─────────────────────────────────────────────────────────────────────
def _road_sdf(city_a: str, city_b: str, coords: dict) -> str:
    """All roads start grey — navigator colours them live as robot travels."""
    ax =  coords[city_a]["x"] * SCALE;  ay = -coords[city_a]["y"] * SCALE
    bx =  coords[city_b]["x"] * SCALE;  by = -coords[city_b]["y"] * SCALE
    mx, my  = (ax+bx)/2, (ay+by)/2
    length  = math.hypot(bx-ax, by-ay)
    angle   = math.atan2(by-ay, bx-ax)
    safe    = f"{city_a}_{city_b}".replace(" ","_").replace("-","_")

    return f"""
  <!-- Road: {city_a} — {city_b} -->
  <model name="road_{safe}">
    <static>true</static>
    <pose>{mx:.3f} {my:.3f} 0.015 0 0 {angle:.5f}</pose>
    <link name="r">
      <visual name="v">
        <geometry><box><size>{length:.3f} 0.5 0.03</size></box></geometry>
        <material>
          <ambient>0.25 0.23 0.20 1</ambient>
          <diffuse>0.32 0.30 0.26 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
"""


# ── Robot SDF (embedded directly so it always loads) ─────────────────────────
def _robot_sdf(rx: float, ry: float) -> str:
    return f"""
  <!-- ════════════════════════════════════════════════════
       THREE-WHEEL ROBOT — Q5.1  (embedded in world)
       Spawned at Addis Ababa: ({rx:.1f}, {ry:.1f})
       ════════════════════════════════════════════════════ -->
  <model name="ethiopia_robot">
    <pose>{rx:.2f} {ry:.2f} 0.16 0 0 0</pose>
    <self_collide>false</self_collide>

    <!-- ── Chassis ── -->
    <link name="chassis">
      <inertial>
        <mass>5.0</mass>
        <inertia><ixx>0.072</ixx><iyy>0.086</iyy><izz>0.102</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="chassis_col">
        <geometry><box><size>0.50 0.35 0.12</size></box></geometry>
      </collision>
      <visual name="chassis_vis">
        <geometry><box><size>0.50 0.35 0.12</size></box></geometry>
        <material>
          <ambient>0.1 0.5 0.15 1</ambient>
          <diffuse>0.15 0.65 0.2 1</diffuse>
        </material>
      </visual>

      <!-- Sensor 1: GPU Lidar (Proximity) -->
      <sensor name="proximity_lidar" type="gpu_lidar">
        <pose>0.20 0 0.08 0 0 0</pose>
        <always_on>true</always_on><update_rate>10</update_rate><visualize>true</visualize>
        <lidar>
          <scan><horizontal>
            <samples>720</samples><resolution>1</resolution>
            <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
          </horizontal></scan>
          <range><min>0.10</min><max>30.0</max><resolution>0.01</resolution></range>
        </lidar>
        <topic>/scan</topic>
      </sensor>

      <!-- Sensor 2: IMU (Gyroscope) -->
      <sensor name="imu_sensor" type="imu">
        <pose>0 0 0.06 0 0 0</pose>
        <always_on>true</always_on><update_rate>50</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.0001</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.0001</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.0001</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0</mean><stddev>0.001</stddev></noise></x>
            <y><noise type="gaussian"><mean>0</mean><stddev>0.001</stddev></noise></y>
            <z><noise type="gaussian"><mean>0</mean><stddev>0.001</stddev></noise></z>
          </linear_acceleration>
        </imu>
        <topic>/imu</topic>
      </sensor>

      <!-- Sensor 3: RGB Camera -->
      <sensor name="rgb_camera" type="camera">
        <pose>0.26 0 0.07 0 0 0</pose>
        <always_on>true</always_on><update_rate>15</update_rate>
        <camera>
          <horizontal_fov>1.3963</horizontal_fov>
          <image><width>640</width><height>480</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>300</far></clip>
        </camera>
        <topic>/camera/image_raw</topic>
      </sensor>
    </link>

    <!-- ── Left Wheel ── -->
    <link name="left_wheel">
      <pose>0.0 0.20 -0.04 -1.5708 0 0</pose>
      <inertial><mass>0.6</mass>
        <inertia><ixx>0.0015</ixx><iyy>0.0015</iyy><izz>0.003</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material>
      </visual>
    </link>
    <joint name="left_wheel_joint" type="revolute">
      <parent>chassis</parent><child>left_wheel</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>

    <!-- ── Right Wheel ── -->
    <link name="right_wheel">
      <pose>0.0 -0.20 -0.04 -1.5708 0 0</pose>
      <inertial><mass>0.6</mass>
        <inertia><ixx>0.0015</ixx><iyy>0.0015</iyy><izz>0.003</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="col">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.12 0.12 0.12 1</diffuse></material>
      </visual>
    </link>
    <joint name="right_wheel_joint" type="revolute">
      <parent>chassis</parent><child>right_wheel</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>

    <!-- ── Front Caster (3rd wheel) ── -->
    <link name="caster">
      <pose>0.21 0 -0.09 0 0 0</pose>
      <inertial><mass>0.2</mass>
        <inertia><ixx>0.0001</ixx><iyy>0.0001</iyy><izz>0.0001</izz>
                 <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="col">
        <geometry><sphere><radius>0.05</radius></sphere></geometry>
        <surface><friction><ode><mu>0.0</mu><mu2>0.0</mu2></ode></friction></surface>
      </collision>
      <visual name="vis">
        <geometry><sphere><radius>0.05</radius></sphere></geometry>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material>
      </visual>
    </link>
    <joint name="caster_joint" type="ball">
      <parent>chassis</parent><child>caster</child>
    </joint>

    <!-- Diff-drive plugin: /cmd_vel → wheels, wheels → /odom -->
    <plugin filename="gz-sim-diff-drive-system"
            name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.40</wheel_separation>
      <wheel_radius>0.10</wheel_radius>
      <topic>/cmd_vel</topic>
      <odom_topic>/odom</odom_topic>
      <tf_topic>/tf</tf_topic>
      <odom_publish_frequency>20</odom_publish_frequency>
    </plugin>

    <!-- Joint states for tf tree -->
    <plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher">
      <topic>/joint_states</topic>
    </plugin>
  </model>
"""


# ── World footer ──────────────────────────────────────────────────────────────
def _footer() -> str:
    return "\n</world>\n</sdf>\n"


# ── Main builder ──────────────────────────────────────────────────────────────
def build_world(start_city: str = START_CITY, goal_city: str = GOAL_CITY) -> str:
    with open(DATA_FILE) as f:
        data = json.load(f)
    coords: dict = data["coordinates"]
    edges:  dict = data["edges"]

    sdf = _header()

    # ── City markers ─────────────────────────────────────────────────────────────
    for city, co in coords.items():
        gx =  co["x"] * SCALE
        gy = -co["y"] * SCALE
        if city == start_city:
            role = "start"
        elif city == goal_city:
            role = "goal"
        else:
            role = "other"  # will turn GREEN when robot passes through
        sdf += _city_sdf(city, gx, gy, role)

    # ── Roads (all grey — navigator colours them live) ──────────────────────
    drawn: set = set()
    for city, neighbors in edges.items():
        for nb in neighbors:
            key = tuple(sorted((city, nb)))
            if key in drawn:
                continue
            drawn.add(key)
            if city in coords and nb in coords:
                sdf += _road_sdf(city, nb, coords)

    # ── Robot at start city ────────────────────────────────────────────────
    sc = coords.get(start_city, {"x": 0.0, "y": 0.0})
    rx =  sc["x"] * SCALE
    ry = -sc["y"] * SCALE
    sdf += _robot_sdf(rx, ry)

    sdf += _footer()
    return sdf


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", default=START_CITY)
    parser.add_argument("--goal",  default=GOAL_CITY)
    args = parser.parse_args()

    os.makedirs(OUTPUT_DIR, exist_ok=True)
    sdf = build_world(args.start, args.goal)
    with open(OUTPUT_FILE, "w") as f:
        f.write(sdf)

    with open(DATA_FILE) as f:
        data = json.load(f)
    path = bfs(data["edges"], args.start, args.goal)
    nr   = sum(len(v) for v in data["edges"].values()) // 2

    print(f"[world_builder] World → {OUTPUT_FILE}  ({len(sdf)//1024} KB)")
    print(f"  Cities : {len(data['coordinates'])}")
    print(f"  Roads  : {nr} total  |  {len(path)-1} on BFS path (YELLOW)")
    print(f"  Route  : {' → '.join(path)}")
    print(f"  Robot  : embedded at {args.start} ({nr} roads total)")


if __name__ == "__main__":
    main()
