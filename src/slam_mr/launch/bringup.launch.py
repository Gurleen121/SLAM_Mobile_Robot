import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument,
                             IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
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

    declare_full_nav2 = DeclareLaunchArgument(
        'full_nav2', default_value='false',
        description='Use Nav2 (global A* + RPP local controller) instead of APF')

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
        condition=UnlessCondition(LaunchConfiguration('full_nav2')),
        parameters=[{
            'goal_x':           8.0,   # map frame: exit ≈ +8 m from SLAM origin
            'goal_y':           0.0,
            'goal_tolerance':   0.6,
            'k_att':            1.5,   # was 0.8 — stronger goal pull so attraction beats repulsion
            'k_rep':            0.4,   # was 0.8 — halved so robot isn't flung backward at 0.5m
            'k_tang':           4.0,   # was 2.5 — stronger bypass to steer around barriers
            'd_influence':      0.7,   # was 1.0 — react only when closer; less premature deflection
            'd_safe':           0.25,  # was 0.33
            'max_linear_vel':   0.30,
            'max_angular_vel':  1.50,
            'angular_kp':       2.20,
            'startup_delay':    10.0,
            'stuck_timeout':    6.0,   # was 7.0 — recover faster when trapped
            'stuck_threshold':  0.15,
        }]
    )

    # ================================================================
    # 5. FULL NAV2 STACK (optional) — pass full_nav2:=true to enable
    #
    #   Global planner: NavFn A* (planner_server)
    #   Local controller: Regulated Pure Pursuit (controller_server)
    #   Behaviour tree: bt_navigator → NavigateToPose action
    #   Goal sender: autonomous_navigator.py sends goal to map(8,0)
    #
    #   RPP advantages over APF for this maze:
    #     - Follows global A* path → no local-minima traps at barrier corners
    #     - Regulated = slows down near obstacles; no oscillation
    #     - Collision detection on lookahead arc; replans if path blocked
    #   Inflation radius tuned to 0.35 m so S-maze gaps (y>0.5 clearance)
    #   stay navigable.
    # ================================================================

    nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        condition=IfCondition(LaunchConfiguration('full_nav2')),
        parameters=[nav2_params]
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        condition=IfCondition(LaunchConfiguration('full_nav2')),
        parameters=[nav2_params]
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('full_nav2')),
        parameters=[nav2_params, {
            # Correct Humble parameter names (not default_bt_xml_filename)
            'default_nav_to_pose_bt_xml': os.path.join(
                pkg_share, 'config', 'navigate_to_pose.xml'),
            'default_nav_through_poses_bt_xml': os.path.join(
                pkg_share, 'config', 'navigate_to_pose.xml'),
        }]
    )

    # Lifecycle manager activates Nav2 nodes in the correct order
    nav2_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        condition=IfCondition(LaunchConfiguration('full_nav2')),
        parameters=[{
            'use_sim_time': True,
            'autostart':    True,
            'node_names':   ['planner_server', 'controller_server', 'bt_navigator']
        }]
    )

    autonomous_navigator = Node(
        package='slam_mr',
        executable='autonomous_navigator.py',
        name='autonomous_navigator',
        output='screen',
        condition=IfCondition(LaunchConfiguration('full_nav2')),
        parameters=[{'use_sim_time': True}],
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
        declare_full_nav2,

        # PRIME on-demand: force NVIDIA GPU for the Ignition Sensors headless EGL context.
        # The Sensors system creates its own EGL rendering scene (headless_rendering=true in world SDF).
        # Without these vars, EGL defaults to Intel iGPU which may not support all OGRE2 features.
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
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

        # APF (default) — runs unless full_nav2:=true
        apf_controller,

        # Full Nav2 stack (optional) — runs when full_nav2:=true
        planner_server,
        controller_server,
        bt_navigator,
        nav2_lifecycle_manager,
        autonomous_navigator,

        # Optional visualisation
        rviz,
    ])
