# ReactiveControlsF1Tenth — Obstacle Avoidance (Sakhir)
Author: William Daniel Amaya Orellana

Reactive controller based on the **Follow the Gap** algorithm implemented in **ROS 2 Humble** for the `f1tenth_gym_ros` simulator. The system is designed and tuned to autonomously navigate the **Sakhir** circuit while avoiding **5 static obstacles** on the track and overtaking a slow-moving **dynamic vehicle**.

## Architecture & Operation (`gap_obs_node.py`)

The `reactive_obs_node` processes LiDAR sensor data in real time to compute a collision-free trajectory and regulate the vehicle's longitudinal speed:

- **Subscribed Topics:**
  - `/scan` (`sensor_msgs/LaserScan`): Range measurements from the LiDAR sensor.
  - `/ego_racecar/odom` (`nav_msgs/Odometry`): Vehicle pose used for lap counting and lap-time telemetry.
- **Published Topics:**
  - `/drive` (`ackermann_msgs/AckermannDriveStamped`): Steering angle and speed commands sent to the actuator.

### Key Features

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

## Tuned Parameters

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
- **Dependencies:** `rclpy`, `numpy`, `sensor_msgs`, `nav_msgs`, `ackermann_msgs`

If you completed the first part, the part that includes gap_node, you will not have problems.

```bash
cd ~/f1tenth_ws
colcon build --packages-select follow_the_gap_pkg
source install/setup.bash
```

## Execution

To run the full simulation on the Sakhir circuit with the 5 static obstacles and the opponent vehicle on track, open three terminals and execute the following commands:

**Terminal 1 (Simulator & Obstacle Map):**
```bash
source ~/f1tenth_ws/install/setup.bash
ros2 launch follow_the_gap_pkg sakhir_obs_sim.launch.py
```

Once Rviz is open, do the following:
- Press Add
- Select RobotModel, this will allow you to see the second robot
- In the RobotModel you added, click on Description topic
- Select opp_robot_description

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
### [Gap_obs_node_Execution_Amaya](https://www.youtube.com/watch?v=OgQEVQNyARY)

<a href="https://www.youtube.com/watch?v=OgQEVQNyARY">
  <img src="https://img.youtube.com/vi/OgQEVQNyARY/maxresdefault.jpg" alt="Gap_obs_node_Execution_Amaya" width="480">
</a>

### [Gap_obs_node_Route_Amaya](https://www.youtube.com/watch?v=gzJl2EDNjEo)

<a href="https://www.youtube.com/watch?v=gzJl2EDNjEo">
  <img src="https://img.youtube.com/vi/gzJl2EDNjEo/maxresdefault.jpg" alt="Gap_obs_node_Route_Amaya" width="480">
</a>

### [Gap_obs_node_Route_Amaya_X4](https://www.youtube.com/watch?v=Sk7rH3DD8tc)

<a href="https://www.youtube.com/watch?v=Sk7rH3DD8tc">
  <img src="https://img.youtube.com/vi/Sk7rH3DD8tc/maxresdefault.jpg" alt="Gap_obs_node_Route_Amaya_X4" width="480">
</a>


### [Gap_obs_node_Execution_Amaya_2nd](https://youtu.be/6VIzSrFa4LQ)

<a href="https://youtu.be/6VIzSrFa4LQ" target="_blank">
  <img src="https://img.youtube.com/vi/6VIzSrFa4LQ/maxresdefault.jpg" alt="Gap_obs_node_Execution_Amaya_2nd" width="600">
</a>

## **Recorded Data**

https://drive.google.com/drive/folders/1jemiAwaH73tLvMzwpNZ2BY9ap1PS-AzD?usp=sharing

### Final console output

![Console Output](https://github.com/DanielReborn01/ReactiveControlsF1Tenth/blob/main/Salida_Consola_Practica.png)
