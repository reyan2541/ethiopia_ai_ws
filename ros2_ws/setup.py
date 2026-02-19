from setuptools import setup
import os
from glob import glob

PKG = "ethiopia_navigation"

setup(
    name=PKG,
    version="1.0.0",
    packages=[PKG],
    data_files=[
        # Required by ament
        ("share/ament_index/resource_index/packages", ["resource/" + PKG]),
        ("share/" + PKG, ["package.xml"]),
        # Launch files
        (os.path.join("share", PKG, "launch"), glob("launch/*.py")),
        # World files
        (os.path.join("share", PKG, "worlds"), glob("worlds/*.world")),
        # Robot model
        (os.path.join("share", PKG, "models", "ethiopia_robot"),
         glob("models/ethiopia_robot/*")),
        # Graph data
        (os.path.join("share", PKG, "data"), glob("data/*.json")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ethiopia AI Student",
    maintainer_email="student@example.com",
    description="Q5 — Three-wheel robot navigating Ethiopian cities in Gazebo using BFS",
    license="MIT",
    entry_points={
        "console_scripts": [
            # Q5.1 — Build robot SDF model
            "build_robot  = ethiopia_navigation.robot_builder:main",
            # Q5.2 — Build Gazebo world
            "build_world  = ethiopia_navigation.world_builder:main",
            # Q5.3 — BFS navigator node
            "navigator    = ethiopia_navigation.navigator:main",
            # Q5.3 — Standalone BFS mission report (no Gazebo needed)
            "mission_report = ethiopia_navigation.mission_report:main",
        ],
    },
)
