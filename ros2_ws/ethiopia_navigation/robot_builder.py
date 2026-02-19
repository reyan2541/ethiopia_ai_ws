#!/usr/bin/env python3
"""
Question 5.1 — Three-Wheel Differential Drive Robot

Generates the robot model as a standalone SDF file:
    ros2_ws/models/ethiopia_robot/model.sdf

Robot specifications:
  Body      : Rectangular chassis (0.5m × 0.35m × 0.12m), green
  Drive     : 2 × driven rear wheels (differential drive)
  Support   : 1 × front caster (ball joint, frictionless)
  Sensor 1  : 360° GPU Lidar  (proximity / obstacle detection, 720 rays, 30 m range)
  Sensor 2  : IMU             (gyroscope + accelerometer, Gaussian noise)
  Sensor 3  : RGB Camera      (640×480, 80° FoV, front-mounted)
  Plugin    : gz-sim-diff-drive-system (responds to /cmd_vel, publishes /odom)
"""

import os

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
MODEL_DIR  = os.path.join(SCRIPT_DIR, "..", "models", "ethiopia_robot")
MODEL_FILE = os.path.join(MODEL_DIR, "model.sdf")
CONFIG_FILE = os.path.join(MODEL_DIR, "model.config")


# ─────────────────────────────────────────────────────────────────────────────
# Robot SDF
# ─────────────────────────────────────────────────────────────────────────────

ROBOT_SDF = """\
<?xml version="1.0"?>
<sdf version="1.8">

  <!--
    ═══════════════════════════════════════════════════════════════════
     QUESTION 5.1 — Ethiopia AI Navigation Robot (SDF model)
     Three-wheel differential-drive robot with three sensors:
       1. GPU Lidar   (proximity sensor)
       2. IMU         (gyroscope + accelerometer)
       3. RGB Camera  (visual sensor)
    ═══════════════════════════════════════════════════════════════════
  -->

  <model name="ethiopia_robot">

    <!-- Robot starts just above the ground -->
    <pose>0 0 0.15 0 0 0</pose>
    <self_collide>false</self_collide>

    <!-- ══════════════════════════════════════════════════════════════
         LINK 1: CHASSIS
         The main body of the robot. Carries all sensors.
         ══════════════════════════════════════════════════════════════ -->
    <link name="chassis">

      <!-- Inertial properties (mass = 5 kg) -->
      <inertial>
        <mass>5.0</mass>
        <inertia>
          <ixx>0.0719</ixx>  <!-- (1/12)*m*(h²+d²) -->
          <iyy>0.0852</iyy>  <!-- (1/12)*m*(w²+d²) -->
          <izz>0.1021</izz>  <!-- (1/12)*m*(w²+h²) -->
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>

      <!-- Collision box -->
      <collision name="chassis_collision">
        <geometry>
          <box><size>0.50 0.35 0.12</size></box>
        </geometry>
      </collision>

      <!-- Visual box — green body -->
      <visual name="chassis_visual">
        <geometry>
          <box><size>0.50 0.35 0.12</size></box>
        </geometry>
        <material>
          <ambient>0.1 0.5 0.15 1</ambient>
          <diffuse>0.15 0.65 0.2 1</diffuse>
          <specular>0.05 0.1 0.05 1</specular>
        </material>
      </visual>

      <!-- ── SENSOR 1: GPU Lidar (Proximity Sensor) ─────────────────
           Mounted on top-front of chassis.
           360° sweep, 720 rays, max range 30 m.
           Published on topic: /scan (type: LaserScan)
           ──────────────────────────────────────────────────────────── -->
      <sensor name="proximity_lidar" type="gpu_lidar">
        <pose>0.20 0 0.08 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>10.0</update_rate>
        <visualize>true</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>720</samples>
              <resolution>1</resolution>
              <min_angle>-3.14159265</min_angle>
              <max_angle>3.14159265</max_angle>
            </horizontal>
          </scan>
          <range>
            <min>0.10</min>
            <max>30.0</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.005</stddev>
          </noise>
        </lidar>
        <topic>/scan</topic>
        <frame_id>lidar_frame</frame_id>
      </sensor>

      <!-- ── SENSOR 2: IMU (Gyroscope + Accelerometer) ─────────────
           Mounted at chassis centre.
           Reports angular velocity + linear acceleration with Gaussian noise.
           Published on topic: /imu (type: Imu)
           ──────────────────────────────────────────────────────────── -->
      <sensor name="imu_sensor" type="imu">
        <pose>0 0 0.06 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>50.0</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.00010</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.00010</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.00010</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><mean>0.0</mean><stddev>0.00100</stddev></noise></x>
            <y><noise type="gaussian"><mean>0.0</mean><stddev>0.00100</stddev></noise></y>
            <z><noise type="gaussian"><mean>0.0</mean><stddev>0.00100</stddev></noise></z>
          </linear_acceleration>
        </imu>
        <topic>/imu</topic>
        <frame_id>imu_frame</frame_id>
      </sensor>

      <!-- ── SENSOR 3: RGB Camera (Visual Sensor) ──────────────────
           Mounted at the front of the chassis.
           640×480 pixels, 80° horizontal FoV.
           Published on topic: /camera/image_raw (type: Image)
           ──────────────────────────────────────────────────────────── -->
      <sensor name="rgb_camera" type="camera">
        <pose>0.26 0 0.06 0 0 0</pose>
        <always_on>true</always_on>
        <update_rate>15.0</update_rate>
        <camera>
          <horizontal_fov>1.39626</horizontal_fov>  <!-- 80° in radians -->
          <image>
            <width>640</width>
            <height>480</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.05</near>
            <far>300.0</far>
          </clip>
          <noise>
            <type>gaussian</type>
            <mean>0.0</mean>
            <stddev>0.007</stddev>
          </noise>
        </camera>
        <topic>/camera/image_raw</topic>
        <frame_id>camera_frame</frame_id>
      </sensor>

    </link>   <!-- end chassis -->

    <!-- ══════════════════════════════════════════════════════════════
         LINK 2: LEFT DRIVE WHEEL
         Rear-left, driven by differential-drive plugin.
         ══════════════════════════════════════════════════════════════ -->
    <link name="left_wheel">
      <!-- Offset: y=+0.195 m from chassis centre, z=-0.04 m (wheel at ground) -->
      <pose>0.0 0.195 -0.04 -1.5707963 0 0</pose>
      <inertial>
        <mass>0.6</mass>
        <inertia>
          <!-- Solid cylinder: Ixx=Iyy=(1/12)*m*(3r²+h²), Izz=(1/2)*m*r² -->
          <ixx>0.00152</ixx><iyy>0.00152</iyy><izz>0.00300</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="lw_col">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="lw_vis">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <material>
          <ambient>0.08 0.08 0.08 1</ambient>
          <diffuse>0.12 0.12 0.12 1</diffuse>
        </material>
      </visual>
    </link>

    <joint name="left_wheel_joint" type="revolute">
      <parent>chassis</parent>
      <child>left_wheel</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e+16</lower><upper>+1e+16</upper></limit>
      </axis>
    </joint>

    <!-- ══════════════════════════════════════════════════════════════
         LINK 3: RIGHT DRIVE WHEEL
         Rear-right, driven by differential-drive plugin.
         ══════════════════════════════════════════════════════════════ -->
    <link name="right_wheel">
      <pose>0.0 -0.195 -0.04 -1.5707963 0 0</pose>
      <inertial>
        <mass>0.6</mass>
        <inertia>
          <ixx>0.00152</ixx><iyy>0.00152</iyy><izz>0.00300</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="rw_col">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="rw_vis">
        <geometry><cylinder><radius>0.10</radius><length>0.05</length></cylinder></geometry>
        <material>
          <ambient>0.08 0.08 0.08 1</ambient>
          <diffuse>0.12 0.12 0.12 1</diffuse>
        </material>
      </visual>
    </link>

    <joint name="right_wheel_joint" type="revolute">
      <parent>chassis</parent>
      <child>right_wheel</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e+16</lower><upper>+1e+16</upper></limit>
      </axis>
    </joint>

    <!-- ══════════════════════════════════════════════════════════════
         LINK 4: FRONT CASTER (third support wheel)
         Ball-joint, zero friction so it swivels freely.
         ══════════════════════════════════════════════════════════════ -->
    <link name="caster">
      <pose>0.21 0 -0.09 0 0 0</pose>
      <inertial>
        <mass>0.2</mass>
        <inertia>
          <!-- Hollow sphere approx -->
          <ixx>0.00010</ixx><iyy>0.00010</iyy><izz>0.00010</izz>
          <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia>
      </inertial>
      <collision name="caster_col">
        <geometry><sphere><radius>0.050</radius></sphere></geometry>
        <surface><friction><ode><mu>0.0</mu><mu2>0.0</mu2></ode></friction></surface>
      </collision>
      <visual name="caster_vis">
        <geometry><sphere><radius>0.050</radius></sphere></geometry>
        <material>
          <ambient>0.3 0.3 0.3 1</ambient>
          <diffuse>0.4 0.4 0.4 1</diffuse>
        </material>
      </visual>
    </link>

    <joint name="caster_joint" type="ball">
      <parent>chassis</parent>
      <child>caster</child>
    </joint>

    <!-- ══════════════════════════════════════════════════════════════
         DIFFERENTIAL DRIVE PLUGIN
         Subscribes: /cmd_vel  (geometry_msgs/Twist)
         Publishes:  /odom     (nav_msgs/Odometry)
         ══════════════════════════════════════════════════════════════ -->
    <plugin filename="gz-sim-diff-drive-system"
            name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint>
      <right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.39</wheel_separation>  <!-- centre-to-centre -->
      <wheel_radius>0.10</wheel_radius>
      <max_linear_acceleration>2.0</max_linear_acceleration>
      <max_angular_acceleration>2.0</max_angular_acceleration>
      <topic>/cmd_vel</topic>
      <odom_topic>/odom</odom_topic>
      <tf_topic>/tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_link</child_frame_id>
      <odom_publish_frequency>20</odom_publish_frequency>
    </plugin>

    <!-- Joint-state publisher (for RViz / tf tree) -->
    <plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher">
      <topic>/joint_states</topic>
    </plugin>

  </model>
</sdf>
"""


MODEL_CONFIG = """\
<?xml version="1.0"?>
<model>
  <name>Ethiopia Navigation Robot</name>
  <version>1.0</version>
  <sdf version="1.8">model.sdf</sdf>
  <author>
    <name>Ethiopia AI Course</name>
    <email>student@example.com</email>
  </author>
  <description>
    Three-wheel differential-drive robot for the Traveling Ethiopia
    AI Search Problem (Question 5). Equipped with:
      - GPU Lidar  (proximity sensor, 360 degrees, 720 rays)
      - IMU        (gyroscope + accelerometer)
      - RGB Camera (640x480, 80-degree FoV)
  </description>
</model>
"""


def main():
    os.makedirs(MODEL_DIR, exist_ok=True)
    with open(MODEL_FILE, "w") as f:
        f.write(ROBOT_SDF)
    with open(CONFIG_FILE, "w") as f:
        f.write(MODEL_CONFIG)
    print(f"[robot_builder] Robot SDF  -> {MODEL_FILE}")
    print(f"[robot_builder] Model cfg  -> {CONFIG_FILE}")
    print(f"[robot_builder] Robot specs:")
    print(f"  Chassis  : 0.50 x 0.35 x 0.12 m  (5.0 kg)")
    print(f"  Wheels   : 2 x driven (r=0.10 m, separation=0.39 m)")
    print(f"  Caster   : 1 x front ball-joint (frictionless)")
    print(f"  Lidar    : 720 rays, 360 deg, 0.1-30.0 m  → /scan")
    print(f"  IMU      : 50 Hz, Gaussian noise            → /imu")
    print(f"  Camera   : 640x480, 80 deg FoV, 15 Hz      → /camera/image_raw")
    print(f"  Drive    : /cmd_vel (Twist)  |  /odom (Odometry)")


if __name__ == "__main__":
    main()
