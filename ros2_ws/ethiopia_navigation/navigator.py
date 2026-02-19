#!/usr/bin/env python3
"""
Question 5.3 — ROS 2 BFS Navigator Node

This ROS 2 node implements an uninformed BFS path-planning agent that:
  1. Reads the Figure 5 city graph from JSON.
  2. Plans the shortest-hop path from START to GOAL using BFS.
  3. Drives the robot through the waypoints in Gazebo by publishing
     geometry_msgs/Twist commands on /cmd_vel.
  4. Reads /odom to track position and detect waypoint arrival.
  5. Publishes mission status on /nav_status (std_msgs/String).

State machine:
  IDLE ──► PLANNING ──► ROTATING ──► DRIVING ──► [next waypoint] ──► ARRIVED

Usage:
    ros2 run ethiopia_navigation navigator \\
         --ros-args -p start:="Addis Ababa" -p goal:="Harar"

Parameters:
    start           (str)   Starting city name  [default: "Addis Ababa"]
    goal            (str)   Goal city name       [default: "Harar"]
    linear_speed    (float) Max forward speed m/s [default: 1.5]
    angular_speed   (float) Max turn speed rad/s  [default: 1.8]
    goal_tolerance  (float) Arrival radius m      [default: 1.5]
"""

import json
import math
import os
import subprocess
import threading
from collections import deque
from enum import Enum, auto

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

try:
    from ament_index_python.packages import get_package_share_directory
    _share = get_package_share_directory("ethiopia_navigation")
    DATA_FILE = os.path.join(_share, "data", "graph_figure5.json")
except Exception:
    # Fallback for running directly from source
    DATA_FILE = os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..", "data", "graph_figure5.json"
    )


# ─────────────────────────────────────────────────────────────────────────────
# Constants
# ─────────────────────────────────────────────────────────────────────────────

SCALE = 20.0   # must match world_builder.py


# ─────────────────────────────────────────────────────────────────────────────
# Robot state machine states
# ─────────────────────────────────────────────────────────────────────────────

class State(Enum):
    IDLE      = auto()   # waiting for first odom
    PLANNING  = auto()   # computing BFS path
    ROTATING  = auto()   # turning toward next waypoint
    DRIVING   = auto()   # moving toward next waypoint
    ARRIVED   = auto()   # mission complete


# ─────────────────────────────────────────────────────────────────────────────
# BFS function (pure Python, no ROS dependency)
# ─────────────────────────────────────────────────────────────────────────────

def bfs(graph: dict, start: str, goal: str) -> list[str] | None:
    """
    Breadth-First Search on the city graph.

    Returns the shortest path (by number of hops) from *start* to *goal*,
    or None if no path exists.

    Complexity: O(V + E)
    """
    if start == goal:
        return [start]

    frontier: deque = deque()
    frontier.append((start, [start]))
    visited: set = set()

    while frontier:
        current, path = frontier.popleft()

        if current in visited:
            continue
        visited.add(current)

        for neighbor in graph.get(current, []):
            if neighbor == goal:
                return path + [neighbor]
            if neighbor not in visited:
                frontier.append((neighbor, path + [neighbor]))

    return None   # no path found


# ─────────────────────────────────────────────────────────────────────────────
# EthiopiaNavigator ROS 2 Node
# ─────────────────────────────────────────────────────────────────────────────

class EthiopiaNavigator(Node):
    """
    ROS 2 node — BFS path planner + waypoint follower.

    The control loop runs at 20 Hz.  Each tick it:
      • advances the state machine
      • publishes a Twist command appropriate for the current state
    """

    def __init__(self):
        super().__init__("ethiopia_navigator")

        # ── ROS parameters ────────────────────────────────────────────────────
        self.declare_parameter("start",          "Addis Ababa")
        self.declare_parameter("goal",           "Harar")
        self.declare_parameter("linear_speed",   1.5)
        self.declare_parameter("angular_speed",  1.8)
        self.declare_parameter("goal_tolerance", 1.5)

        self.start_city     = self.get_parameter("start").value
        self.goal_city      = self.get_parameter("goal").value
        self.linear_speed   = self.get_parameter("linear_speed").value
        self.angular_speed  = self.get_parameter("angular_speed").value
        self.goal_tolerance = self.get_parameter("goal_tolerance").value

        # ── Load graph ────────────────────────────────────────────────────────
        with open(DATA_FILE) as f:
            data = json.load(f)
        self.graph  : dict = data["edges"]
        self.coords : dict = data["coordinates"]

        # ── Robot pose (from /odom) ───────────────────────────────────────────
        self.x   : float = 0.0
        self.y   : float = 0.0
        self.yaw : float = 0.0

        # ── Mission state ─────────────────────────────────────────────────────
        self.state         : State     = State.IDLE
        self.path          : list[str] = []
        self.waypoint_idx  : int       = 0
        self.odom_received : bool      = False
        self.segment_count : int       = 0   # for unique road highlight names

        # ── Publishers & subscribers ─────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,  "/cmd_vel",    10)
        self.status_pub = self.create_publisher(String, "/nav_status", 10)
        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)

        # ── Control loop at 20 Hz ─────────────────────────────────────────────
        self.timer = self.create_timer(0.05, self._control_loop)

        self.get_logger().info("=" * 56)
        self.get_logger().info("  Ethiopia Navigator started")
        self.get_logger().info(f"  Mission : {self.start_city} → {self.goal_city}")
        self.get_logger().info(f"  Speed   : linear={self.linear_speed} m/s"
                               f"  angular={self.angular_speed} rad/s")
        self.get_logger().info("=" * 56)

    # ── Odometry callback ────────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry) -> None:
        """Update robot pose from odometry."""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        # quaternion → yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

        if not self.odom_received:
            self.odom_received = True
            self.get_logger().info("Odometry received — ready to navigate.")

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _city_pos(self, city: str) -> tuple[float, float]:
        """Convert JSON coordinates → Gazebo world metres."""
        co = self.coords[city]
        return co["x"] * SCALE, -co["y"] * SCALE   # flip Y

    def _stop(self) -> None:
        """Publish zero velocity."""
        self.cmd_pub.publish(Twist())

    def _publish_status(self, msg: str) -> None:
        s = String()
        s.data = msg
        self.status_pub.publish(s)

    def _highlight_road(self, city_a: str, city_b: str) -> None:
        """
        Spawn a bright yellow flat box OVER the road segment city_a→city_b
        to show the route the robot has just covered.  This runs in a
        background thread so the control loop is not blocked.
        """
        def _spawn():
            try:
                co_a = self.coords[city_a]
                co_b = self.coords[city_b]
                ax =  co_a["x"] * SCALE;  ay = -co_a["y"] * SCALE
                bx =  co_b["x"] * SCALE;  by = -co_b["y"] * SCALE
                mx  = (ax + bx) / 2.0
                my  = (ay + by) / 2.0
                length = math.hypot(bx - ax, by - ay)
                angle  = math.atan2(by - ay, bx - ax)

                self.segment_count += 1
                name = f"route_hl_{self.segment_count}"

                # Bright yellow highlight box (sits just above the grey road)
                sdf = (
                    f'<sdf version="1.8">'
                    f'<model name="{name}">'
                    f'<static>true</static>'
                    f'<pose>{mx:.3f} {my:.3f} 0.045 0 0 {angle:.5f}</pose>'
                    f'<link name="l">'
                    f'<visual name="v">'
                    f'<geometry><box><size>{length:.3f} 1.0 0.04</size></box></geometry>'
                    f'<material>'
                    f'<ambient>1.0 0.80 0.0 1</ambient>'
                    f'<diffuse>1.0 0.90 0.0 1</diffuse>'
                    f'<specular>0.3 0.3 0.0 1</specular>'
                    f'</material>'
                    f'</visual>'
                    f'</link>'
                    f'</model>'
                    f'</sdf>'
                )

                subprocess.run(
                    [
                        "gz", "service",
                        "-s", "/world/ethiopia_world/create",
                        "--reqtype",  "gz.msgs.EntityFactory",
                        "--reptype",  "gz.msgs.Boolean",
                        "--timeout",  "2000",
                        "--req",      f'sdf: "{sdf.replace(chr(34), chr(92)+chr(34))}"',
                    ],
                    capture_output=True,
                    timeout=3,
                )
                self.get_logger().info(
                    f"  [viz] Road highlighted: {city_a} → {city_b}"
                )
            except Exception as e:
                self.get_logger().warn(f"  [viz] Road highlight failed: {e}")

        threading.Thread(target=_spawn, daemon=True).start()

    # ── State machine ─────────────────────────────────────────────────────────

    def _control_loop(self) -> None:
        """Main 20 Hz control loop."""

        if self.state == State.IDLE:
            if self.odom_received:
                self.state = State.PLANNING

        elif self.state == State.PLANNING:
            self._do_planning()

        elif self.state == State.ROTATING:
            self._do_rotating()

        elif self.state == State.DRIVING:
            self._do_driving()

        elif self.state == State.ARRIVED:
            pass   # done

    # ── PLANNING ──────────────────────────────────────────────────────────────

    def _do_planning(self) -> None:
        self.get_logger().info("Running BFS …")
        self.path = bfs(self.graph, self.start_city, self.goal_city)

        if not self.path:
            self.get_logger().error(
                f"BFS found NO path from {self.start_city} to {self.goal_city}!"
            )
            self.state = State.ARRIVED
            return

        self.get_logger().info(
            f"BFS path ({len(self.path)} cities, {len(self.path)-1} hops):"
        )
        for i, city in enumerate(self.path):
            self.get_logger().info(f"  [{i}] {city}")

        self._publish_status("NAVIGATING")
        self.waypoint_idx = 1   # index 0 = start (we are already there)
        self.state = State.ROTATING

    # ── ROTATING ──────────────────────────────────────────────────────────────

    def _do_rotating(self) -> None:
        """Rotate in place until facing the next waypoint."""
        if self.waypoint_idx >= len(self.path):
            self._on_mission_complete()
            return

        target_city = self.path[self.waypoint_idx]
        tx, ty = self._city_pos(target_city)

        dx = tx - self.x
        dy = ty - self.y
        desired_yaw = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(desired_yaw - self.yaw),
            math.cos(desired_yaw - self.yaw)
        )

        if abs(heading_error) < 0.05:   # ~3° tolerance
            self._stop()
            self.state = State.DRIVING
            return

        cmd = Twist()
        # Proportional angular control, capped at angular_speed
        cmd.angular.z = max(
            -self.angular_speed,
            min(self.angular_speed, 2.5 * heading_error)
        )
        cmd.linear.x = 0.0
        self.cmd_pub.publish(cmd)

    # ── DRIVING ───────────────────────────────────────────────────────────────

    def _do_driving(self) -> None:
        """Drive forward toward the current waypoint."""
        if self.waypoint_idx >= len(self.path):
            self._on_mission_complete()
            return

        target_city = self.path[self.waypoint_idx]
        tx, ty = self._city_pos(target_city)

        dx   = tx - self.x
        dy   = ty - self.y
        dist = math.hypot(dx, dy)

        # ── Arrived at waypoint ─────────────────────────────────────────────
        if dist < self.goal_tolerance:
            self._stop()
            self.get_logger().info(
                f"✓ Reached [{self.waypoint_idx}] {target_city}  "
                f"(remaining: {len(self.path) - self.waypoint_idx - 1})"
            )
            self._publish_status(f"REACHED:{target_city}")

            # ── Highlight the road segment just completed (live in Gazebo) ──
            prev_city = self.path[self.waypoint_idx - 1]
            self._highlight_road(prev_city, target_city)

            self.waypoint_idx += 1

            if self.waypoint_idx >= len(self.path):
                self._on_mission_complete()
            else:
                self.state = State.ROTATING   # align to next waypoint
            return


        # ── Compute heading correction ──────────────────────────────────────
        desired_yaw   = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(desired_yaw - self.yaw),
            math.cos(desired_yaw - self.yaw)
        )

        cmd = Twist()

        if abs(heading_error) > 0.3:
            # Significant misalignment: slow down and correct
            cmd.linear.x  = 0.3
            cmd.angular.z = self.angular_speed * math.copysign(1.0, heading_error)
        else:
            # On track: proportional speed + small correction
            speed_factor  = min(1.0, dist / (SCALE * 0.5))   # ramp up
            cmd.linear.x  = self.linear_speed * speed_factor
            cmd.angular.z = 3.0 * heading_error               # P controller

        self.cmd_pub.publish(cmd)

    # ── Mission complete ──────────────────────────────────────────────────────

    def _on_mission_complete(self) -> None:
        self._stop()
        self.state = State.ARRIVED
        self.get_logger().info("=" * 56)
        self.get_logger().info("  ✓  MISSION COMPLETE")
        self.get_logger().info(
            f"  Arrived at: {self.goal_city}"
        )
        self.get_logger().info(
            f"  Path taken: {' → '.join(self.path)}"
        )
        self.get_logger().info("=" * 56)
        self._publish_status(f"ARRIVED:{self.goal_city}")


# ─────────────────────────────────────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = EthiopiaNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Interrupted by user.")
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
