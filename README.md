<p align="center">
  <img src=".github/assets/banner.png" alt="Traveling Ethiopia: AI Search" width="100%"/>
</p>

<h1 align="center">Traveling Ethiopia: AI Search</h1>

<p align="center"><i>BFS, DFS, uniform-cost, A* and minimax search over a state-space graph of Ethiopian cities</i></p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white" alt="Python"/>
  <img src="https://img.shields.io/badge/Search-BFS_·_DFS_·_UCS_·_A*-d97706?style=for-the-badge" alt="Search"/>
  <img src="https://img.shields.io/badge/Adversarial-Minimax-b45309?style=for-the-badge" alt="Adversarial"/>
  <img src="https://img.shields.io/badge/ROS_2-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 2"/>
  <img src="https://img.shields.io/badge/License-MIT-16a34a?style=for-the-badge" alt="License"/>
</p>

<p align="center">
  <a href="#questions-summary"><b>Questions</b></a> · <a href="#how-to-run"><b>How to run</b></a> · <a href="https://my-portfolio-main-anwar.vercel.app"><b>Author</b></a>
</p>

---

An AI course project implementing various search algorithms on Ethiopian cities
state-space graphs. All **five questions** are fully implemented and ready to present.

> **Note**: See [REQUIREMENTS.md](./REQUIREMENTS.md) for environment setup and dependencies.

---

## Project Structure

```
traveling-ethiopia-ai-search/
├── README.md                           ← This file
├── requirements.txt                    ← Python dependencies
├── visualizer.py                       ← GUI Server (Flask-free)
├── run_all.py                          ← One-click runner for Q1–Q4
├── Figures/                            ← Problem figures (Figures 1–5)
├── gui/                                ← Visualizer Frontend (HTML/JS)
├── data/                               ← Graph data in JSON format
│   ├── graph_figure1.json              ← 78 cities, unweighted (Q1)
│   ├── graph_figure2.json              ← 78 cities, weighted edges (Q2)
│   ├── graph_figure3.json              ← 78 cities, weighted + heuristics (Q3)
│   ├── graph_figure4.json              ← Adversarial game tree (Q4)
│   └── graph_figure5.json              ← Relaxed graph, ~35 cities (Q5)
├── src/                                ← Source code for Q1–Q4
│   ├── question1_bfs_dfs.py            ← BFS & DFS
│   ├── question2_ucs.py               ← UCS + Multi-goal UCS
│   ├── question3_astar.py             ← A* Search
│   └── question4_minimax.py           ← MiniMax Search
└── ros2_ws/                            ← ROS 2 package for Q5
    ├── ... (ROS 2 workspace files)
```

---

## How to Run

### 1. The Interactive Visualizer (Recommended)
The project includes a web-based visualizer to see the algorithms in action step-by-step.

```bash
# Start the visualizer server
python3 visualizer.py
```
Then open [http://localhost:8080](http://localhost:8080) in your browser.

### 2. Terminal-based Scripts (Questions 1–4)

```bash
# Run ALL questions at once
python3 run_all.py

# Or run individually
python3 src/question1_bfs_dfs.py
python3 src/question2_ucs.py
python3 src/question3_astar.py
python3 src/question4_minimax.py
```

### 3. Question 5 (Requires ROS 2 Humble + Gazebo)

```bash
# Step 1 — Generate the Gazebo world file
cd ros2_ws
python3 ethiopia_navigation/world_builder.py

# Step 2 — Build the ROS 2 package
colcon build --packages-select ethiopia_navigation
source install/setup.bash

# Step 3 — Launch Gazebo simulation
ros2 launch ethiopia_navigation ethiopia_nav.launch.py

# Step 4 — In a new terminal, run the navigator
source install/setup.bash
ros2 run ethiopia_navigation navigator --ros-args -p start:="Addis Ababa" -p goal:="Harar"
```

---

## Questions Summary

### Question 1 — BFS & DFS (Figure 1)
- **1.1** Converts the state-space graph into an adjacency list (Python `dict`).
- **1.2** `GraphSearcher` class accepts graph, start, goal, and strategy (`'bfs'` or `'dfs'`), returns the solution path.
- BFS uses a **Queue** (FIFO) — guarantees shortest path by number of edges.
- DFS uses a **Stack** (LIFO) — explores depth-first, may find a longer path.

### Question 2 — Uniform Cost Search (Figure 2)
- **2.1** Converts the weighted graph into `dict[city, dict[neighbor, cost]]`.
- **2.2** UCS finds optimal path from **Addis Ababa → Lalibela** (cost = 30).
- **2.3** Multi-goal UCS visits 8 cities (Axum, Gondar, Lalibela, Babile, Jimma, Bale, Sof Oumer, Arba Minch) using greedy nearest-first strategy preserving local optimum (total cost = 232).

### Question 3 — A* Search (Figure 3)
- A* Search finds optimal path from **Addis Ababa → Moyale** (cost = 26, 9 nodes expanded).
- Path: Addis Ababa → Adama → Batu → Shashemene → Hawassa → Dilla → Bule Hora → Yabello → Moyale
- f(n) = g(n) + h(n) remains constant at 26 along the optimal path (perfect heuristic).

### Question 4 — MiniMax Search (Figure 4)
- Adversary (MIN) at Addis Ababa, Agent (MAX) wants best coffee.
- Best achievable coffee quality: **7/10** (via Kaffa).
- Decision path: Addis Ababa → Ambo → Buta Jirra → Worabe → Kaffa.
- The adversary steers away from Gedo (which could yield 8/10).

---

## Interactive Visualizer Features

The `visualizer.py` serves a custom application at `localhost:8080` with the following features:
- **Step-by-Step Animation**: Watch the frontier expand and nodes get visited in real-time.
- **Geography-Aware Layout**: Cities are placed in a layout roughly matching Ethiopia's map.
- **Algorithm Toggle**: Switch between BFS, DFS, UCS, and A* instantly to compare their exploration patterns.
- **MiniMax Game Tree**: A dedicated view for Question 4 showing the adversarial decision process and terminal utility values.
- **Performance Stats**: View path length, total cost, and node counts for each run.

---

### Question 5 — Robot Navigation (Figure 5)
- **5.1** Three-wheel differential-drive robot with: Lidar (proximity), IMU (gyroscope), RGB Camera.
- **5.2** Gazebo `.sdf` world with all cities from Figure 5 on a Cartesian grid, plus roads.
- **5.3** ROS 2 node using **BFS** (uninformed search) to plan and navigate between any two cities.

---

## 👤 Author

**Anwar Gashaw Yimam**: AI Engineer & Full-Stack Developer · MSc in Artificial Intelligence, Addis Ababa University

<p>
  <a href="https://my-portfolio-main-anwar.vercel.app"><img src="https://img.shields.io/badge/Portfolio-0f766e?style=for-the-badge&logo=vercel&logoColor=white" alt="Portfolio"/></a>
  <a href="https://www.linkedin.com/in/anwar-gashaw-yimam-518335260/"><img src="https://img.shields.io/badge/LinkedIn-0A66C2?style=for-the-badge&logo=linkedin&logoColor=white" alt="LinkedIn"/></a>
  <a href="https://github.com/reyan2541"><img src="https://img.shields.io/badge/GitHub-181717?style=for-the-badge&logo=github&logoColor=white" alt="GitHub"/></a>
</p>

## 📄 License

Released under the [MIT License](LICENSE). If this project helped you, consider giving it a ⭐.
