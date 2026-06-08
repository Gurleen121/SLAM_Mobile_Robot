# SLAM Mobile Robot — Autonomous S-Maze Navigation

A fully simulated autonomous mobile robot that builds a map of an unknown S-shaped maze in real time using **SLAM Toolbox** and navigates from entry to exit using the **Nav2 A\* global planner** and **Regulated Pure Pursuit (RPP) controller** — all inside **Ignition Gazebo Fortress** with **ROS 2 Humble**.
**Video:** [[Watch 48-second navigation demo](https://github.com/user-attachments/assets/477b4675-7b5a-4f8e-bfc8-d1b45009c34b )](#) 
![S-maze navigation demo](https://github.com/user-attachments/assets/fa57a39d-f99d-4dad-b1f5-da0060faf3ea)

---

## Stack

| Layer | Technology |
|---|---|
| Simulation | Ignition Gazebo 6 (Fortress) |
| Robot framework | ROS 2 Humble |
| Mapping | SLAM Toolbox — online async |
| Global planner | Nav2 NavFn A\* |
| Local controller | Nav2 Regulated Pure Pursuit (RPP) |
| Sensor bridge | ros_gz_bridge (parameter_bridge) |

---

## How It Works

```
Ignition Gazebo
  └─ GPU LiDAR ──/scan──────► ros_gz_bridge ──/scan_raw──► scan_frame_fixer ──/scan──►┐
  └─ DiffDrive  ──/tf────────► ros_gz_bridge ──/tf─────────────────────────────────────┤
                                                                                        ▼
                                                                                 SLAM Toolbox
                                                                           (map → odom TF + /map)
                                                                                        │
                                                                               Nav2 planner_server
                                                                               (A* on occupancy grid)
                                                                                        │ global path
                                                                              Nav2 controller_server
                                                                              (RPP tracks the path)
                                                                                        │ /cmd_vel
                                                                               ros_gz_bridge
                                                                                        │
                                                                               DiffDrive plugin
```

1. **Gazebo** spawns the robot at the maze entry and simulates a 360° GPU LiDAR at 10 Hz.
2. **SLAM Toolbox** processes scans and incrementally builds an occupancy grid, publishing the `map → odom` transform as the robot explores.
3. **Nav2** receives the live map. The **A\*** planner computes a global collision-free path on the costmap. The **Regulated Pure Pursuit** controller tracks that path — slowing near obstacles, replanning at 1 Hz as new map areas are revealed.
4. **autonomous_navigator** sends four sequential waypoints that thread both S-maze barriers and reach the EXIT.
5. **scan_frame_fixer** corrects the Gazebo-scoped LiDAR `frame_id` to `laser_frame` so SLAM Toolbox can resolve it in the TF tree.

---

## S-Maze Layout

```
 y  -5      -1.5    0    +1.5     +5
    ├────────╫────────────╫────────┤   x = +5  (north / exit wall)
    │        ║            ║  EXIT  │
    │        ║  BARRIER 2 ║  ●  ● │   barrier_2: covers y = [-0.5 .. +5]
    │        ║            ║        │              gap at y < -0.5
    │        ╫ - - - - - -╫        │
    │        ║            ║        │
    │  ENTRY ║  BARRIER 1 ║        │   barrier_1: covers y = [-5 .. +0.5]
    │  ●  ●  ║            ║        │              gap at y > +0.5
    ├────────╫────────────╫────────┤   x = -5  (south / entry wall)

Robot spawn:  world (-4,  0)  →  map ( 0, 0)
Goal (EXIT):  world (+4,  0)  →  map (+8, 0)
```

Additional scattered obstacles: two cylinders (near entry and exit) and one box (mid-corridor).

---

## Waypoint Sequence

`autonomous_navigator.py` sends these four Nav2 goals in order (map frame):

| # | Position | Purpose |
|---|---|---|
| 1 | (2.5, +1.2) | Approach barrier 1 — enter the northern gap (y > +0.5) |
| 2 | (4.0, +0.8) | Through barrier 1, mid-corridor |
| 3 | (5.5, −1.2) | Approach barrier 2 — enter the southern gap (y < −0.5) |
| 4 | (8.0,  0.0) | EXIT |

If a waypoint is rejected (costmap not yet expanded that far), the navigator retries every 4 seconds until the SLAM map grows enough to plan.

---

## Package Structure

```
slam_mr/
├── config/
│   ├── mapper_params_online_async.yaml   # SLAM Toolbox parameters
│   ├── nav2_params.yaml                  # A* planner + RPP controller + costmap config
│   ├── navigate_to_pose.xml              # Behaviour Tree (ComputePath + FollowPath + ClearCostmap)
│   ├── ros_gz_bridge.yaml                # Gazebo ↔ ROS 2 topic bridge config (explicit directions)
│   └── robot.rviz                        # RViz layout
├── launch/
│   └── bringup.launch.py                 # Full system launch
├── scripts/
│   ├── autonomous_navigator.py           # Sends Nav2 NavigateToPose waypoint goals
│   └── scan_frame_fixer.py              # Relays /scan_raw → /scan with correct frame_id
├── urdf/
│   └── robot.urdf.xacro                  # Differential-drive robot + GPU LiDAR
└── worlds/
    └── slam_world.sdf                    # S-maze world with headless sensor rendering
```

---

## Prerequisites

```bash
sudo apt install \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-ros-gz \
  ros-humble-robot-state-publisher \
  ros-humble-xacro \
  ros-humble-rviz2
```

> **GPU note:** The GPU LiDAR sensor requires OGRE2. On NVIDIA Optimus / PRIME laptops the launch file automatically sets `__NV_PRIME_RENDER_OFFLOAD=1` so Gazebo uses the discrete GPU for headless sensor rendering.

---

## Build and Run

```bash
# Clone and build
git clone https://github.com/Gurleen121/SLAM_Mobile_Robot.git
cd SLAM_Mobile_Robot
colcon build --symlink-install
source install/setup.bash

# Launch (Nav2 A* + RPP + SLAM + RViz)
ros2 launch slam_mr bringup.launch.py rviz:=true full_nav2:=true
```

If a stale Gazebo process is running from a previous session:
```bash
pkill -f "ign gazebo"; pkill -f "ruby.*ign"; sleep 2
```

---

## Expected Terminal Output

```
[scan_frame_fixer] ScanFrameFixer: forwarded 50 scans in last 5s ✓
[Nav] Waypoint 1/4: (2.5, 1.2)   → Waypoint 1 reached!
[Nav] Waypoint 2/4: (4.0, 0.8)   → Waypoint 2 reached!
[Nav] Waypoint 3/4: (5.5,-1.2)   → Waypoint 3 reached!
[Nav] Waypoint 4/4: (8.0, 0.0)   → Waypoint 4 reached!
[Nav] *** All waypoints done — robot at EXIT! ***
```

Full traversal from entry to exit in approximately 40 seconds.

---

## License

Apache 2.0 — see `src/slam_mr/package.xml`.
