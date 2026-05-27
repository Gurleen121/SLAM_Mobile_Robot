# SLAM Mobile Robot — Autonomous Maze Navigation

A fully simulated autonomous mobile robot that navigates through an S-shaped obstacle maze using **SLAM-based localisation** and a **reactive Artificial Potential Field (APF)** controller — all inside **Ignition Gazebo (Fortress)** with **ROS 2 Humble**.

---

## Demo

https://github.com/user-attachments/assets/Simulation.mp4

> Robot navigating the S-maze from ENTRY (green pad) to EXIT (red pillars) using APF + SLAM.

![Gazebo World](media/screenshots/gazebo_world.png)
*The S-shaped maze world: entry zone (green), two barrier walls, cylindrical and box obstacles, exit zone (red pillars).*

![Robot Moving](media/screenshots/robot_moving.png)
*Robot actively navigating through the first passage.*

---

## Architecture

```
Ignition Gazebo
  └─ DiffDrive plugin  ──/tf (odom→base_footprint)──►  ros_gz_bridge
  └─ GPU LiDAR sensor  ──/scan_raw──────────────────►  ros_gz_bridge
                                                              │
                                                    scan_frame_fixer
                                                    (fixes frame_id)
                                                              │ /scan
                                                        slam_toolbox
                                                    (map→odom TF + /map)
                                                              │
                                                     apf_controller
                                              (reads TF pose + /scan)
                                                              │ /cmd_vel
                                                       ros_gz_bridge
                                                              │
                                                   DiffDrive plugin
```

### Key components

| Node | Role |
|---|---|
| `slam_toolbox` | Online async SLAM — builds occupancy map, publishes `map→odom` TF |
| `scan_frame_fixer` | Relay node — rewrites LiDAR `frame_id` from Gazebo's internal name to `laser_frame` so slam_toolbox can look up the TF chain |
| `apf_controller` | Reactive navigation brain — APF forces from SLAM pose + LiDAR scan → `/cmd_vel` |
| `ros_gz_bridge` | Bidirectional ROS 2 ↔ Gazebo topic translation |
| `robot_state_publisher` | Publishes `base_footprint→laser_frame` static TF from URDF |

---

## Robot

3-wheeled differential drive robot (`mr_robot`):

- **Drive**: 2 rear wheels (DiffDrive plugin), 1 front caster
- **Sensor**: 360° GPU LiDAR (270 rays, 8 m range, 10 Hz)
- **Footprint**: ~0.3 m wide, 0.4 m long
- **Max speed**: 0.30 m/s linear, 1.50 rad/s angular

---

## APF Controller

The robot uses a **goal-directed Artificial Potential Field** with a **tangential bypass** extension to handle narrow passages and avoid orbit traps.

### Forces

```
F_att = k_att × unit(goal − robot)          — constant pull toward exit
F_rep = Σ k_rep × (1/d − 1/d_inf) / d²     — Khatib repulsion per LiDAR hit
F_tang = Σ k_tang × block × (goal_unit − (goal·rep)×rep_unit)
                                             — tangential bypass for blocking obstacles
```

`F_tang` activates only when an obstacle is **between the robot and the goal** (`dot(rep, goal) < 0`). It steers the robot *around* obstacles rather than letting it orbit.

### States

```
WAITING  →  DRIVING  →  DONE
                ↕
            RECOVERING  (spin 5 s if stuck)
```

### Parameters (tunable via launch file)

| Parameter | Default | Description |
|---|---|---|
| `goal_x` / `goal_y` | `8.0` / `0.0` | Exit in map frame (robot spawns at world −4 m, so map +8 m = world +4 m) |
| `k_att` | `0.8` | Attractive force gain |
| `k_rep` | `0.8` | Radial repulsion gain |
| `k_tang` | `1.0` | Tangential bypass gain |
| `d_influence` | `1.0` | Obstacle influence radius (m) |
| `d_safe` | `0.33` | Danger zone — linear speed scaled down below this clearance |
| `startup_delay` | `10.0` | Wait for SLAM to warm up before driving |
| `stuck_timeout` | `7.0` | Progress check window (s) |
| `stuck_threshold` | `0.15` | Minimum progress per window (m) |

---

## World

`worlds/slam_world.sdf` — enclosed rectangular arena (~10 × 8 m):

| Object | Description |
|---|---|
| `barrier_1`, `barrier_2` | Two S-shaped horizontal walls forcing slalom navigation |
| `obs_cyl_start` | Cylinder near entry |
| `obs_box_mid` | Box obstacle in the mid-section |
| `obs_cyl_exit` | Cylinder near exit |
| Entry zone | Green floor pad + green pillars at `(−4, 0)` |
| Exit zone | Red floor pad + red pillars at `(+4, 0)` |

---

## Prerequisites

| Dependency | Version |
|---|---|
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| Ignition Gazebo | Fortress (gz-sim 6) |
| ros_gz | Humble |
| slam_toolbox | Humble |
| Python | 3.10+ |
| numpy | any |

```bash
sudo apt install ros-humble-slam-toolbox \
                 ros-humble-ros-gz \
                 ros-humble-robot-state-publisher \
                 ros-humble-xacro \
                 ros-humble-rviz2 \
                 python3-numpy
```

> **NVIDIA GPU note**: This project requires OGRE2 for the GPU LiDAR sensor.
> On laptops with NVIDIA PRIME on-demand (hybrid graphics), the launch file automatically sets
> `__NV_PRIME_RENDER_OFFLOAD=1` and selects the NVIDIA EGL vendor so Gazebo uses the dGPU.
> If you have an AMD/Intel-only system, change `gpu_lidar` → `lidar` in `urdf/robot.urdf.xacro`
> and `ogre2` → `ogre` in `worlds/slam_world.sdf`.

---

## Build & Run

```bash
# 1. Clone
git clone https://github.com/<your-username>/SLAM_MR.git
cd SLAM_MR

# 2. Build
colcon build --packages-select slam_mr

# 3. Source
source install/setup.bash

# 4. Launch
ros2 launch slam_mr bringup.launch.py

# Optional: open RViz2 alongside
ros2 launch slam_mr bringup.launch.py rviz:=true
```

The robot waits 10 seconds for SLAM to initialise, then starts driving autonomously toward the exit.

---

## File Structure

```
src/slam_mr/
├── CMakeLists.txt
├── package.xml
├── launch/
│   └── bringup.launch.py          # Full simulation launch
├── urdf/
│   └── robot.urdf.xacro           # Robot URDF (3-wheel diff drive + GPU LiDAR)
├── worlds/
│   └── slam_world.sdf             # S-maze Gazebo world
├── config/
│   ├── mapper_params_online_async.yaml   # slam_toolbox settings
│   ├── ros_gz_bridge.yaml                # ROS2↔Gazebo topic bridge config
│   ├── nav2_params.yaml                  # Nav2 params (retained, not used by APF)
│   └── robot.rviz                        # RViz2 config
└── scripts/
    ├── apf_controller.py          # APF navigation controller (primary)
    ├── bubble_band_controller.py  # Bubble Band controller (legacy)
    ├── scan_frame_fixer.py        # LiDAR frame_id relay
    └── autonomous_navigator.py    # Early nav prototype
media/
├── Simulation.mp4                 # Video proof
└── screenshots/
    ├── gazebo_world.png
    ├── robot_moving.png
    └── robot_circling_obstacle.png
```

---

## Technical Notes

### Why `scan_frame_fixer` is needed

Ignition Gazebo collapses URDF fixed joints when converting URDF→SDF. The LiDAR ends up inside `base_footprint`, so every scan arrives with `frame_id = 'mr_robot/base_footprint/lidar'`. This name doesn't exist in the ROS 2 TF tree (which uses `laser_frame`), causing slam_toolbox to silently drop all scans. `scan_frame_fixer` relays `/scan_raw` → `/scan` with the correct `frame_id`.

### Why APF over Nav2 global planner

The bubble-band + Nav2 approach required the full Nav2 lifecycle stack and a global costmap. It suffered from band collapse (bubble radii ballooning when no obstacle data), use_sim_time timer races, and a dependency on `/odom` that wasn't needed. The APF controller is stateless, needs only the SLAM TF and the LiDAR scan, starts in under a second, and the tangential bypass extension handles the orbit-trap problem in narrow passages.

### NVIDIA PRIME on-demand

Without forcing NVIDIA EGL, Ignition's Sensors plugin defaults to the Intel iGPU. OGRE2 fails to initialise on DRI2/Intel, the GPU LiDAR produces no data, and SLAM never gets a scan. The fix: set `__NV_PRIME_RENDER_OFFLOAD=1` and `__EGL_VENDOR_LIBRARY_FILENAMES` in the launch file before spawning Gazebo.

---

## License

Apache 2.0 — see `src/slam_mr/package.xml`.
