# ReactiveControlsF1Tenth — Obstacle Avoidance (Sakhir)
Author: William Daniel Amaya Orellana

Reactive controller based on the **Follow the Gap** algorithm implemented in **ROS 2 Humble** for the `f1tenth_gym_ros` simulator. The system is designed and tuned to autonomously navigate the **Sakhir** circuit while avoiding static obstacles on the track and overtaking slow-moving **dynamic vehicles** (supporting both 2-vehicle and 4-vehicle multi-agent scenarios).

## Architecture & Operation

### 1. Ego Overtaking Controller (`gap_obs_node.py`)

The `reactive_obs_node` processes LiDAR sensor data in real time to compute a collision-free trajectory and regulate the vehicle's longitudinal speed:

- **Subscribed Topics:**
  - `/scan` (`sensor_msgs/LaserScan`): Range measurements from the LiDAR sensor.
  - `/ego_racecar/odom` (`nav_msgs/Odometry`): Vehicle pose used for lap counting and lap-time telemetry.
- **Published Topics:**
  - `/drive` (`ackermann_msgs/AckermannDriveStamped`): Steering angle and speed commands sent to the actuator.

#### Key Features

1. **Preprocessing & FOV Cropping:** Limits the lateral field of view (`fov_ratio = 0.16`) and applies a moving-average filter (`window_size = 3`) with a capped maximum range of `10.5 m` to eliminate measurement noise.
2. **Disparity Extender:** Detects abrupt depth jumps greater than `0.35 m` (wall edges or obstacles) and projects the chassis safety half-width (`car_half_width = 0.40 m`) onto adjacent beams to prevent side collisions during overtakes.
3. **Adaptive Safety Bubble:** Zeroes out beams around the closest detected obstacle using a dynamic radius of `0.45 m` when obstacles are present (`closest_dist < 5.5 m` or `true_front_dist < 7.0 m`) and `0.42 m` on an open track.
4. **Weighted Target Point Selection:**
   - **Avoidance mode (`has_obstacle = True`):** Weights `80%` toward the deepest point of the gap and `20%` toward the center to ensure a wide avoidance maneuver.
   - **Cruising mode (`has_obstacle = False`):** Weights `35%` depth and `65%` center to stabilize the racing line on straights and open corners.
5. **Longitudinal Control & Steering Smoothing:**
   - Adaptive exponential steering filter (`alpha = 0.72` for rapid avoidance, `alpha = 0.45` for cruising) with a `0.012 rad` deadband.
   - Continuous speed profile between `2.1 m/s` (hairpins/tight maneuvers) and `9.5 m/s` (clear straights), constrained by acceleration (`0.45 m/s²` per cycle) and braking (`0.90 m/s²` per cycle) ramps, plus a `4.5 m/s` safety cap when an obstacle is closer than `1.4 m`.
6. **Live Stopwatch (10 Laps):** Automatically logs current lap time, best lap, cumulative time, and final average in the console upon completing 10 laps.

### 2. Multi-Agent Bridge (`multi_gym_bridge.py` — 4 Vehicles)

Since the standard `f1tenth_gym_ros` bridge only supports up to 2 vehicles, `multi_gym_bridge.py` extends the `f110_gym:f110-v0` environment to simulate **4 simultaneous vehicles** (`ego_racecar`, `opp_racecar`, `opp2_racecar`, and `opp3_racecar`):

- **Agent Topics & Namespaces:**
  - **Ego (`ego_racecar`):** `/scan`, `/ego_racecar/odom`, `/drive`
  - **Opponent 1 (`opp_racecar`):** `/opp_scan`, `/opp_racecar/odom`, `/opp_drive`
  - **Opponent 2 (`opp2_racecar`):** `/opp2_scan`, `/opp2_racecar/odom`, `/opp2_drive`
  - **Opponent 3 (`opp3_racecar`):** `/opp3_scan`, `/opp3_racecar/odom`, `/opp3_drive`
- **Opponent Control (`opp_gap_node.py`):** Three independent instances of `opp_gap_node` are launched via ROS 2 topic remapping so each opponent navigates autonomously without modifying the node's source code.

## Tuned Parameters (`gap_obs_node.py`)

| Parameter | Value | Description |
| :--- | :---: | :--- |
| `max_lidar_dist` | `10.5 m` | Maximum processed distance from the LiDAR scan. |
| `fov_ratio` | `0.16` | Fraction cropped from each lateral end of the field of view. |
| `disparity_threshold` | `0.35 m` | Minimum jump between consecutive beams to trigger disparity extension. |
| `car_half_width` | `0.40 m` | Lateral safety margin projected over detected edges. |
| `straight_speed` | `9.5 m/s` | Target speed on straights with front clearance `>= 11.0 m`. |
| `corner_speed` | `5.8 m/s` | Target speed in medium corners (`5.0 m` – `11.0 m`). |
| `hairpin_speed` | `2.1 m/s` | Minimum speed in tight hairpins or narrow avoidance maneuvers. |
| `target_laps` | `10` | Target lap count for the final statistical summary. |

## Requirements & Build

- **Operating System:** Ubuntu 22.04
- **ROS 2:** Humble
- **Simulator:** `f1tenth_gym` and `f1tenth_gym_ros`
- **Dependencies:** `rclpy`, `numpy`, `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `ackermann_msgs`, `tf2_ros`, `transforms3d`

```bash
cd ~/f1tenth_ws
colcon build --packages-select follow_the_gap_pkg --symlink-install
source install/setup.bash
```

## Execution

### Scenario A: 2-Vehicle Simulation (`Sakhir_map_obs` — 5 Static Obstacles + 1 Opponent)

Open three terminals and execute the following commands:

**Terminal 1 (Simulator & Obstacle Map):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 launch follow_the_gap_pkg sakhir_obs_sim.launch.py
```

Once RViz is open, add the opponent model:
- Press **Add** → **By display type** → **RobotModel**
- Set **Description Topic** to `/opp_robot_description`

**Terminal 2 (Slow Opponent Vehicle):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 run follow_the_gap_pkg opp_gap_node
```

**Terminal 3 (Ego Overtaking Controller):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 run follow_the_gap_pkg gap_obs_node
```

**Terminal 4-Vehicle Lap & Speed Monitor (`lap_monitor_node.py`)**

To display real-time lap counts, current speed, total time, and lap-by-lap splits for all 4 vehicles (`EGO`, `OPP`, `OPP2`, `OPP3`) simultaneously in a 2×2 `tmux` grid:

```bash
tmux kill-session -t f1tenth 2>/dev/null; \
tmux new-session -d -s f1tenth "source ~/f1tenth_ws/install/setup.bash && ros2 run follow_the_gap_pkg lap_monitor_node --ros-args -p namespace:=ego_racecar -p label:=EGO -p start_y:=0.0" \; \
  split-window -h "source ~/f1tenth_ws/install/setup.bash && ros2 run follow_the_gap_pkg lap_monitor_node --ros-args -p namespace:=opp_racecar -p label:=OPP -p start_y:=2.5" \; \
  select-pane -t 0 \; \
  split-window -v "source ~/f1tenth_ws/install/setup.bash && ros2 run follow_the_gap_pkg lap_monitor_node --ros-args -p namespace:=opp2_racecar -p label:=OPP2 -p start_y:=5.0" \; \
  select-pane -t 2 \; \
  split-window -v "source ~/f1tenth_ws/install/setup.bash && ros2 run follow_the_gap_pkg lap_monitor_node --ros-args -p namespace:=opp3_racecar -p label:=OPP3 -p start_y:=7.5" \; \
  attach-session -t f1tenth
```

*(To close the 4-pane grid once the run finishes, press `Ctrl + B`, type `:kill-session`, and press `Enter`.)*

---

### Scenario B: 4-Vehicle Simulations (`Sakhir_map_2nd` & `Sakhir_map_obs_2nd`)

Both 2nd-edition maps (`Sakhir_map_2nd` without static obstacles and `Sakhir_map_obs_2nd` with static obstacles) run **4 vehicles** (`1 Ego + 3 Opponents`) using a single environment launcher and 3 terminals:

**Terminal 1 (4-Vehicle Simulator & RViz2):** Choose **one** of the two maps to launch:

- **Option 1: Sakhir 2nd Track** (4 vehicles, no static obstacles)
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 launch follow_the_gap_pkg sakhir_2nd_sim.launch.py
```

- **Option 2: Sakhir 2nd Track with Static Obstacles** (4 vehicles + static obstacles)
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 launch follow_the_gap_pkg sakhir_obs_2nd_sim.launch.py
```

*(Note: If the extra opponent meshes are not yet saved in your RViz config, press **Add → RobotModel** in RViz2 and assign `/opp_robot_description`, `/opp2_robot_description`, and `/opp3_robot_description`.)*

**Terminal 2 (Launch All 3 Opponent Vehicles):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 run follow_the_gap_pkg opp_gap_node --ros-args -r __node:=opp1_gap_node -r opp_scan:=/opp_scan -r opp_drive:=/opp_drive & \
ros2 run follow_the_gap_pkg opp_gap_node --ros-args -r __node:=opp2_gap_node -r opp_scan:=/opp2_scan -r opp_drive:=/opp2_drive & \
ros2 run follow_the_gap_pkg opp_gap_node --ros-args -r __node:=opp3_gap_node -r opp_scan:=/opp3_scan -r opp_drive:=/opp3_drive & \
wait
```

**Terminal 3 (Ego Overtaking Controller & Live Stopwatch):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 run follow_the_gap_pkg gap_obs_node
```

### [Gap_obs_node_Execution_Amaya](https://www.youtube.com/watch?v=OgQEVQNyARY)

<a href="https://www.youtube.com/watch?v=OgQEVQNyARY">
  <img src="https://img.youtube.com/vi/OgQEVQNyARY/maxresdefault.jpg" alt="Gap_obs_node_Execution_Amaya" width="480">
</a>

### [Gap_obs_node_Route_Amaya](https://www.youtube.com/watch?v=gzJl2EDNjEo)

<a href="https://www.youtube.com/watch?v=gzJl2EDNjEo">
  <img src="https://img.youtube.com/vi/gzJl2EDNjEo/maxresdefault.jpg" alt="Gap_obs_node_Route_Amaya" width="480">
</a>

### [Gap_obs_node_Route_Amaya_X4](https://www.youtube.com/watch?v=Sk7rH3DD8tc)

<a href="https://www.youtube.com/watch?v=Sk7rH3DD8tc" target="_blank">
  <img src="https://img.youtube.com/vi/Sk7rH3DD8tc/hqdefault.jpg" alt="Gap_obs_node_Route_Amaya_X4" width="480">
</a>

### [Gap_obs_node_Execution_Amaya_2nd](https://youtu.be/6VIzSrFa4LQ)

<a href="https://youtu.be/6VIzSrFa4LQ" target="_blank">
  <img src="https://img.youtube.com/vi/6VIzSrFa4LQ/maxresdefault.jpg" alt="Gap_obs_node_Execution_Amaya_2nd" width="600">
</a>


### [Gap_node_4cars_execution_Amaya](https://youtu.be/JI23QcY-9iw)

<a href="https://youtu.be/JI23QcY-9iw" target="_blank">
  <img src="https://img.youtube.com/vi/JI23QcY-9iw/hqdefault.jpg" alt="Gap_obs_node_4cars_execution_Amaya" width="600">
</a>

### [Gap_obs_node_4cars_execution_Amaya_2nd](https://youtu.be/vE8wm5dQ3oY)

<a href="https://youtu.be/vE8wm5dQ3oY" target="_blank">
  <img src="https://img.youtube.com/vi/vE8wm5dQ3oY/hqdefault.jpg" alt="Gap_node_4cars_execution_Amaya_2nd" width="600">
</a>


## **Recorded Data**

[https://drive.google.com/drive/folders/1jemiAwaH73tLvMzwpNZ2BY9ap1PS-AzD?usp=sharing](https://drive.google.com/drive/folders/1jemiAwaH73tLvMzwpNZ2BY9ap1PS-AzD?usp=sharing)

### Final console output

![Console Output](https://github.com/DanielReborn01/ReactiveControlsF1Tenth/blob/main/Salida_Consola_Practica.png)
