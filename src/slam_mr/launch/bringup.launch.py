import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():

    # ── Package paths ────────────────────────────────────────────────
    pkg_share  = get_package_share_directory('slam_mr')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    try:
        pkg_slam = get_package_share_directory('slam_toolbox')
        slam_launch = os.path.join(pkg_slam, 'launch', 'online_async_launch.py')
    except Exception:
        slam_launch = None

    # ── Parse URDF ──────────────────────────────────────────────────
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    robot_desc = {'robot_description': xacro.process_file(xacro_file).toxml()}

    # ── Launch arguments ─────────────────────────────────────────────
    declare_rviz = DeclareLaunchArgument(
        'rviz', default_value='false',
        description='Open RViz2 for visualisation')

    # ================================================================
    # 1. SIMULATION — Gazebo world + robot spawner
    # ================================================================

    world_file = os.path.join(pkg_share, 'worlds', 'slam_world.sdf')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': True}, robot_desc]
    )

    # Robot spawns at the ENTRY zone: x=-4, y=0, yaw=0 (facing exit at +x)
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name',  'mr_robot',
            '-topic', 'robot_description',
            '-x', '-4.0',
            '-y',  '0.0',
            '-z',  '0.15',
            '-Y',  '0.0',
        ],
        output='screen'
    )

    # ================================================================
    # 2. BRIDGES — Gazebo <-> ROS2 topic translation
    #
    #   Configured via config/ros_gz_bridge.yaml (NOT inline arguments).
    #   The parameter_bridge ignores Node-level remappings= when creating
    #   its dynamic publishers, so we must specify both gz_topic_name and
    #   ros_topic_name explicitly in the YAML config.
    #
    #   Gazebo topic                     ROS2 topic
    #   ──────────────────────────────── ──────────────
    #   /clock                        →  /clock
    #   /model/mr_robot/cmd_vel       ←  /cmd_vel
    #   /model/mr_robot/odom          →  /odom
    #   /model/mr_robot/tf            →  /tf          ← CRITICAL for slam_toolbox
    #   /scan                         →  /scan_raw    ← scan_frame_fixer fixes frame_id
    #   /model/mr_robot/joint_states  →  /joint_states
    # ================================================================

    bridge_config = os.path.join(pkg_share, 'config', 'ros_gz_bridge.yaml')
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen'
    )

    # ================================================================
    # 2b. SCAN FRAME FIXER — fix Ignition Gazebo frame_id mismatch
    #
    #   Problem: Ignition Gazebo collapses all URDF fixed joints when
    #   converting URDF→SDF.  The laser sensor ends up in the
    #   'base_footprint' link, so every LaserScan message arrives with
    #     frame_id = 'mr_robot/base_footprint/lidar'
    #   But robot_state_publisher only knows about 'laser_frame'.
    #   slam_toolbox drops every scan because it can't find
    #   'mr_robot/base_footprint/lidar' in the TF tree → map frame
    #   is never published → everything downstream stalls.
    #
    #   Fix: relay node subscribes to /scan_raw (raw Gazebo scan),
    #   overwrites frame_id → 'laser_frame', republishes to /scan.
    #   slam_toolbox reads /scan with correct frame_id and can resolve
    #   the TF chain: laser_frame → base_footprint → odom → map.
    # ================================================================
    scan_frame_fixer = Node(
        package='slam_mr',
        executable='scan_frame_fixer.py',
        name='scan_frame_fixer',
        output='screen',
        parameters=[{'target_frame': 'laser_frame'}]  # no use_sim_time: relay uses wall clock
    )

    # ================================================================
    # 3. SLAM — slam_toolbox builds the map incrementally from /scan
    #
    #   Publishes:  /map  (nav_msgs/OccupancyGrid, updated continuously)
    #               /tf   (map → odom transform)
    # ================================================================

    slam_params = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    if slam_launch:
        slam_toolbox = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                'slam_params_file': slam_params,
                'use_sim_time':     'true'
            }.items()
        )
    else:
        slam_toolbox = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params, {'use_sim_time': True}]
        )

    # ================================================================
    # 4. APF CONTROLLER — reactive navigation brain
    #
    #   Pure Artificial Potential Field controller:
    #     • F_att = k_att × unit(goal − robot)   — constant pull toward exit
    #     • F_rep = Σ Khatib potentials from LiDAR hits — pushes away from walls
    #     • Net force → desired heading → cmd_vel
    #
    #   No global planner or Nav2 needed.  Needs only:
    #     - SLAM pose  (map → base_footprint TF from slam_toolbox)
    #     - LiDAR scan (/scan from scan_frame_fixer)
    #
    #   goal_x=8.0: robot spawns at world(-4,0); SLAM origin ≈ world(-4,0),
    #   so exit at world(+4,0) ≈ map(+8,0).
    # ================================================================

    apf_controller = Node(
        package='slam_mr',
        executable='apf_controller.py',
        name='apf_controller',
        output='screen',
        parameters=[{
            'goal_x':           8.0,   # map frame: exit ≈ +8 m from SLAM origin
            'goal_y':           0.0,
            'goal_tolerance':   0.6,   # m — success radius
            'k_att':            0.8,   # attractive force gain
            'k_rep':            0.8,   # radial repulsion gain
            'k_tang':           1.0,   # tangential bypass gain (breaks orbit traps)
            'd_influence':      1.0,   # obstacle influence radius (m)
            'd_safe':           0.33,  # danger zone (m) — slow down below this clearance
            'max_linear_vel':   0.30,  # m/s
            'max_angular_vel':  1.50,  # rad/s
            'angular_kp':       2.20,
            'startup_delay':    10.0,  # s — wait for SLAM to warm up
            'stuck_timeout':    7.0,   # s — progress check window
            'stuck_threshold':  0.15,  # m — min progress per window
        }]
    )

    # ================================================================
    # 6. RVIZ2 (optional) — pass rviz:=true to enable
    # ================================================================

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'config', 'robot.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )

    # ================================================================
    # Launch order:
    #   Gazebo → spawn_robot (needs robot_description)
    #   bridge  (needs Gazebo topics to exist)
    #   scan_frame_fixer → /scan with correct frame_id
    #   slam_toolbox (needs /scan) → publishes map→odom TF
    #   apf_controller (waits startup_delay, then drives toward goal)
    # ================================================================

    return LaunchDescription([
        declare_rviz,

        # PRIME on-demand: force NVIDIA GPU for the Ignition Sensors rendering context.
        # Without these, the Sensors plugin defaults to Intel iGPU (EGL/DRI2 fails)
        # → OGRE2 cannot init → lidar sensor produces zero data.
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
        SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES',
                               '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'),

        # Simulation
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        scan_frame_fixer,      # rewrites frame_id 'mr_robot/base_footprint/lidar' → 'laser_frame'

        # SLAM mapping
        slam_toolbox,

        # APF navigation controller (drives the robot using potential fields)
        apf_controller,

        # Optional visualisation
        rviz,
    ])
