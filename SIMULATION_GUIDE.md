# NaviChair AI — ROS 2 & Gazebo Simulation Cheat Sheet

Quick copy-paste guide for building, running **Mapping Mode (SLAM)**, running **Navigation + Cognitive AI Mode**, teleporting obstacles, and testing every Proposal Section 10 scenario in **WSL (`Ubuntu-24.04` / ROS 2 Jazzy)**.

> **Rule of thumb:** Every time you open a **new WSL terminal tab**, run these 3 lines first:
> ```bash
> cd ~/cognitive-computing-latest/cognitive-computing
> source /opt/ros/jazzy/setup.bash
> source install/setup.bash
> ```
> Always use **`Ctrl+C`** (not `Ctrl+Z`) to stop ROS 2 nodes cleanly.

---

## 1. Build Commands (Only Needed After Code/Texture Changes)

```bash
cd ~/cognitive-computing-latest/cognitive-computing
source /opt/ros/jazzy/setup.bash
colcon build --paths navichair_sim navichair_cognitive --symlink-install
source install/setup.bash
```
- If you add **new files/folders** (such as new PNG textures in `navichair_sim/worlds/textures/`), add `--cmake-force-configure`:
  ```bash
  colcon build --paths navichair_sim navichair_cognitive --symlink-install --cmake-force-configure
  ```
- *(We use `--paths navichair_sim navichair_cognitive` to skip the outdated duplicate in `src/navichair_cognitive/`.)*

---

## 2. Mode A: Autonomous SLAM Mapping Mode (Proposal Phase 1)

> **Important:** Close Nav2 (`bringup_launch.py`) and `cognitive_node` before running Mapping Mode so `slam_toolbox` and `amcl` do not conflict.

### Terminal 1 — Gazebo Hospital World & Robot
```bash
ros2 launch navichair_sim sim.launch.py
```

### Terminal 2 — SLAM Toolbox (Tuned for Crisp 2-Floor Scan)
```bash
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true \
  slam_params_file:=$HOME/cognitive-computing-latest/cognitive-computing/navichair_sim/config/slam_params.yaml
```

### Terminal 3 — RViz2 (Watch the Map Build Live)
```bash
rviz2
```
One-time setup inside RViz2:
1. **Global Options → Fixed Frame:** `map`
2. **Add → Map** → Topic: `/map`
3. **Add → LaserScan** → Topic: `/scan`, Size (m): `0.05`
4. **Add → RobotModel** → Description Topic: `/robot_description` *(type and press Enter)*

### Terminal 4 — Drive & Scan (Auto or Manual)
- **Autonomous Frontier Exploration (Recommended — `IR-MAP-02` & `IR-MAP-06`):**
  ```bash
  ros2 run navichair_cognitive auto_explorer
  ```
  *(Optional live coverage monitor: `ros2 topic echo /exploration_status std_msgs/msg/String --full-length`)*
- **Manual Keyboard Driving (Fallback):**
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```
  *(Press `z` 2–3 times to slow down; `i` forward, `,` reverse, `j`/`l` turn, `k` stop.)*

### Save the Scanned Map (Terminal 5)
```bash
ros2 run nav2_map_server map_saver_cli -f ~/cognitive-computing-latest/cognitive-computing/navichair_sim/maps/scanned_hospital_map
```

### How to Clear & Restart a Fresh Scan
`Ctrl+C` and relaunch **Terminal 1 (Gazebo)**, **Terminal 2 (`slam_toolbox`)**, and **Terminal 4 (`auto_explorer`)**. Keep RViz2 open — it clears automatically.

---

## 3. Mode B: Autonomous Navigation + Cognitive AI (Proposal Phase 3)

> **Important:** Close `slam_toolbox` and `auto_explorer` first.

### Terminal 1 — Gazebo Simulation
```bash
ros2 launch navichair_sim sim.launch.py
```

### Terminal 2 — Nav2 (Map + AMCL + A* Planner + Costmaps)
Using **your SLAM-scanned 2-floor map** (`scanned_hospital_map.yaml`, currently synced with `hospital_graph.json` and `nav2_params.yaml` `initial_pose: [0.0, 0.0]`):
```bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True \
  map:=$HOME/cognitive-computing-latest/cognitive-computing/navichair_sim/maps/scanned_hospital_map.yaml \
  params_file:=$HOME/cognitive-computing-latest/cognitive-computing/navichair_sim/config/nav2_params.yaml
```
Wait ~5–8 seconds until Terminal 2 prints **`Managed nodes are active`**.

### Terminal 3 — RViz2 (Nav2 View)
```bash
ros2 launch nav2_bringup rviz_launch.py
```
- To show all `[F1]` / `[F2]` destination pads & floor banners: **Add → By topic → `/destination_markers` → MarkerArray**.
- *(If the red LiDAR dots ever drift off the black walls, click **2D Pose Estimate** in the top toolbar and click-drag on the robot's actual Gazebo position & direction.)*

### Terminal 4 — Cognitive AI Node (Fuzzy + Rule-Based Engine)
- **Normal Cognitive Mode (`COGNITIVE_FUZZY_RULES`):**
  ```bash
  ros2 run navichair_cognitive cognitive_node
  ```
- **Baseline Mode (for SCSE3103 Section 10.1 Comparison — fixed 0.70m stop):**
  ```bash
  ros2 run navichair_cognitive cognitive_node --ros-args -p baseline_mode:=true
  ```

### Terminal 5 — Live AI Inspector Topics
- **Cognitive Decisions, Fuzzy Scores & Floor Changes (Primary):**
  ```bash
  ros2 topic echo /cognitive_decision std_msgs/msg/String --full-length
  ```
- **Shared Fleet Obstacle Reports (optional extra tab):**
  ```bash
  ros2 topic echo /shared_obstacles_out std_msgs/msg/String --full-length
  ```
- **Candidate Permanent Map Updates (optional extra tab — triggers after ≥ 25s & ≥ 50 obs):**
  ```bash
  ros2 topic echo /candidate_map_update std_msgs/msg/String --full-length
  ```

---

## 4. Terminal 6 — Destinations & Gazebo Obstacle Teleport Commands

### Send a Destination Goal (`/destination_request`)
All **8 valid destinations** (case-sensitive, from `navichair_cognitive/config/hospital_graph.json`):

| Floor | Destination | Copy-Paste Command |
| :---: | :--- | :--- |
| **F1** | `Reception` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Reception'}"` |
| **F1** | `Ward A` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Ward A'}"` |
| **F1** | `Ward B` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Ward B'}"` |
| **F1** | `Emergency` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Emergency'}"` |
| **F1** | `Pharmacy` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Pharmacy'}"` |
| **F1** | `Consultation Room` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'Consultation Room'}"` |
| **F2** | `F2 - ICU` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'F2 - ICU'}"` |
| **F2** | `F2 - Lab` | `ros2 topic pub --once /destination_request std_msgs/msg/String "{data: 'F2 - Lab'}"` |

---

### Teleport Dynamic Obstacles in Gazebo (`hospital.sdf`)
There are **4 movable obstacle models**: `temp_trolley_1`, `temp_trolley_2`, `temp_box_1`, `temp_stretcher`.

- **Block Floor 2 East Corridor (between `F2 - ICU` and `F2 - Lab`):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_trolley_2", position: {x: 8.4, y: 0.0, z: 0.225}'
  ```
- **Block Floor 1 Center Corridor B (`-0.5, 0.0`):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_trolley_1", position: {x: -0.5, y: 0.0, z: 0.225}'
  ```
- **Block Floor 1 North Corridor A (`-0.5, 3.0`):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_stretcher", position: {x: -0.5, y: 3.0, z: 0.225}'
  ```
- **Block Floor 1 South Corridor C (`-0.5, -3.0`):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_stretcher", position: {x: -0.5, y: -3.0, z: 0.225}'
  ```
- **Block the Elevator Doorway (`4.0, 0.0`):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_stretcher", position: {x: 4.0, y: 0.0, z: 0.225}'
  ```
- **Park Obstacles Back Outside the Hospital (Clear the Path):**
  ```bash
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_trolley_1", position: {x: -4.0, y: 5.3, z: 0.225}'
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_trolley_2", position: {x: -2.5, y: 5.3, z: 0.225}'
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_box_1", position: {x: -1.0, y: 5.3, z: 0.20}'
  gz service -s /world/hospital/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req 'name: "temp_stretcher", position: {x: 0.5, y: 5.3, z: 0.225}'
  ```

---

## 5. Complete Test Case Playbook (Proposal Section 10)

| # | Test Scenario | How to Trigger (Terminal 6) | Expected Output (Terminal 5) |
| :-: | :--- | :--- | :--- |
| **1** | **Cross-Floor Navigation** | Send `'F2 - ICU'` from Reception | `CONTINUE` → `FLOOR_CHANGE` (`Floor 1 → Floor 2`) → `ARRIVED` |
| **2** | **Temporary Obstacle (`WAIT → CONTINUE`)** | Drop `temp_trolley_2` in path, wait 3–4s, then park it back outside before 8s | `WAIT` (`~85`) → resumes `CONTINUE` without unnecessary detour |
| **3** | **Persistent Obstacle (`WAIT → REROUTE`)** | Drop `temp_trolley_2` at `(8.4, 0.0)` and send `'F2 - Lab'` from `F2 - ICU` | `0–3s: WAIT (~84)` → `3–8s: fuzzy shift` → `≥8s: REROUTE` + broadcasts `/shared_obstacles_out` → `ARRIVED` |
| **4** | **Fleet Shared Awareness (`REQUEST_ASSISTANCE`)** | Block one corridor with a trolley **and** inject a Robot 02 report blocking the alternative corridor (command below) | `alt_route_score` drops to `0.0` → halts & outputs `REQUEST_ASSISTANCE` |
| **5** | **Emergency Stop Override** | Publish `true` to `/emergency_stop` while moving (command below) | Immediate hard safety `STOP` (overrides fuzzy logic) |
| **6** | **Candidate Structural Map Change** | Leave an obstacle in front (`< 1.5m`) for **≥ 25 seconds** (≥ 50 scans) | Publishes candidate JSON on `/candidate_map_update` for admin review |
| **7** | **Baseline vs. Cognitive Comparison** | Restart Terminal 4 with `--ros-args -p baseline_mode:=true` and repeat Test 3 | `"mode": "BASELINE_THRESHOLD"` — simple fixed `< 0.70m` stop, no fuzzy scoring or rerouting |

### Extra Commands for Tests 4 & 5
- **Simulate Robot 02 Shared Obstacle Report (Test 4):**
  ```bash
  ros2 topic pub --once /shared_obstacles_in std_msgs/msg/String \
    '{data: "{\"robot_id\": \"navichair_02\", \"obstacle_id\": \"OBS_R2\", \"x\": 11.7, \"y\": 5.05, \"corridor\": \"N_F2_CORR_NORTH\", \"confidence\": 0.9, \"status\": \"active\"}"}'
  ```
- **Activate / Release Emergency Stop (Test 5):**
  ```bash
  # Activate E-Stop
  ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"
  # Release E-Stop
  ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"
  ```

---

## 6. Labeling Coordinates on Any New Scanned Map (`WEB-18` Workflow)

If you scan a brand-new map and want to record `(x, y)` coordinates for `hospital_graph.json`:
1. Launch Nav2 with your new `.yaml` map and open RViz2.
2. In a terminal, run:
   ```bash
   ros2 topic echo /clicked_point geometry_msgs/msg/PointStamped
   ```
3. Click **Publish Point** on the RViz2 top toolbar and click each room — copy the printed `(x, y)` values into `navichair_cognitive/config/hospital_graph.json`.

---

## 7. Quick Troubleshooting
- **`[RTPS_TRANSPORT_SHM Error]` in WSL:** Harmless FastDDS shared-memory warning in WSL2; ROS 2 automatically falls back to UDP.
- **`WARNING: topic [...] does not appear to be published yet`:** Add the message type explicitly when echoing (e.g. `ros2 topic echo /cognitive_decision std_msgs/msg/String --full-length`).
- **`Nav2 rejected the goal`:** Wait until Terminal 2 prints `Managed nodes are active` (or check that `initial_pose` in `nav2_params.yaml` matches the map's Reception coordinate).
