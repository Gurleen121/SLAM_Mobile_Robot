#!/usr/bin/env python3
"""
Bubble Band (Elastic Band) Controller for ROS2 SLAM Navigation.

Implements the elastic band algorithm from Quinlan & Khatib (1993).
A "band" is a sequence of overlapping bubbles, each centered on a path
waypoint with radius equal to the local obstacle clearance minus the
robot safety radius. Elastic internal forces keep bubbles connected
while obstacle repulsion forces deform the band away from obstacles.

Architecture:
  - Calls Nav2 ComputePathToPose to get a global path (start -> exit)
  - Converts path to bubble sequence, computes clearance from LiDAR scan
  - Iteratively deforms: elastic pull between neighbors + obstacle repulsion
  - Follows the leading bubble with a simple proportional controller
  - Replans periodically as SLAM builds the map

Topics:
  Sub: /scan (LaserScan), /odom (Odometry)
  Pub: /cmd_vel (Twist), /bubble_band_markers (MarkerArray)
Action Client: compute_path_to_pose (nav2_msgs/action/ComputePathToPose)
"""

import math
import time
from dataclasses import dataclass
from typing import List, Optional

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros
from tf2_ros import TransformException

from nav2_msgs.action import ComputePathToPose

# ros_gz_bridge publishes sensor topics with Best Effort QoS.
# Default ROS2 subscriptions use Reliable → incompatible, no messages received.
# Use qos_profile_sensor_data (Best Effort) for /scan and /odom.
from rclpy.qos import qos_profile_sensor_data


@dataclass
class Bubble:
    x: float
    y: float
    # Free-space radius: clearance(x,y) - safety_radius, clamped to [0, ∞)
    radius: float


class BubbleBandController(Node):

    # State machine
    S_WAIT    = 'WAITING_FOR_SENSORS'
    S_PLAN    = 'PLANNING'
    S_EXEC    = 'EXECUTING'
    S_REACHED = 'REACHED'
    S_RECOVER = 'RECOVERY'

    def __init__(self):
        super().__init__('bubble_band_controller')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('goal_x',             4.0)
        self.declare_parameter('goal_y',             0.0)
        self.declare_parameter('robot_radius',       0.30)   # m
        self.declare_parameter('safety_margin',      0.12)   # extra clearance on top of robot_radius
        self.declare_parameter('influence_radius',   1.20)   # obstacle repulsion range (m)
        self.declare_parameter('elastic_k',          0.35)   # spring constant
        self.declare_parameter('repulsion_k',        0.70)   # obstacle repulsion strength
        self.declare_parameter('max_move_per_step',  0.06)   # max bubble displacement per deform step
        self.declare_parameter('deform_iterations',  8)      # elastic band deform cycles per control tick
        self.declare_parameter('max_bubbles',        55)     # cap on band length
        self.declare_parameter('goal_tolerance',     0.40)   # m
        self.declare_parameter('max_linear_vel',     0.35)   # m/s
        self.declare_parameter('max_angular_vel',    1.30)   # rad/s
        self.declare_parameter('linear_kp',          0.50)
        self.declare_parameter('angular_kp',         2.00)
        self.declare_parameter('lookahead_distance', 0.75)   # m ahead of robot to target
        self.declare_parameter('replan_interval',    8.0)    # s between forced replans
        self.declare_parameter('startup_delay',      12.0)   # s to wait before first plan

        g = self.get_parameter
        self.goal_x         = g('goal_x').value
        self.goal_y         = g('goal_y').value
        self.robot_r        = g('robot_radius').value
        self.safety_r       = self.robot_r + g('safety_margin').value
        self.influence_r    = g('influence_radius').value
        self.elastic_k      = g('elastic_k').value
        self.repulsion_k    = g('repulsion_k').value
        self.max_move       = g('max_move_per_step').value
        self.deform_iters   = g('deform_iterations').value
        self.max_bubbles    = g('max_bubbles').value
        self.goal_tol       = g('goal_tolerance').value
        self.max_lin        = g('max_linear_vel').value
        self.max_ang        = g('max_angular_vel').value
        self.lin_kp         = g('linear_kp').value
        self.ang_kp         = g('angular_kp').value
        self.lookahead_d    = g('lookahead_distance').value
        self.replan_ivl     = g('replan_interval').value
        self.startup_delay  = g('startup_delay').value

        # ── State ───────────────────────────────────────────────────
        self.state          = self.S_WAIT
        self.rx = self.ry = self.ryaw = 0.0       # robot pose in map frame
        self.band: List[Bubble] = []
        self.obstacles      = np.zeros((0, 2), dtype=np.float32)  # map-frame scan hits
        self.scan_ok        = False
        self._planning      = False
        self.node_start     = time.time()
        self.last_plan_time = 0.0
        self.recover_start  = 0.0
        self._tick          = 0      # loop counter for throttled logging

        # ── TF2 ─────────────────────────────────────────────────────
        self.tf_buf = tf2_ros.Buffer()
        self.tf_ls  = tf2_ros.TransformListener(self.tf_buf, self)

        # ── Publishers ──────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,       '/cmd_vel',             10)
        self.marker_pub = self.create_publisher(MarkerArray, '/bubble_band_markers', 10)

        # ── Subscribers & Action (ReentrantCallbackGroup enables
        #    concurrent action callbacks alongside the timer) ────────
        cb = ReentrantCallbackGroup()
        # Use Best Effort QoS to match ros_gz_bridge publisher QoS
        self.create_subscription(LaserScan, '/scan', self._scan_cb,
                                 qos_profile_sensor_data, callback_group=cb)
        self._plan_ac = ActionClient(
            self, ComputePathToPose, 'compute_path_to_pose', callback_group=cb)

        # ── 10 Hz control timer ─────────────────────────────────────
        self.create_timer(0.10, self._loop, callback_group=cb)

        self.get_logger().info(
            f'[BubbleBand] Controller started. Goal: ({self.goal_x:.2f}, {self.goal_y:.2f})')

    # ================================================================
    # Callbacks
    # ================================================================

    def _update_pose(self) -> bool:
        """Fetch robot pose in map frame via TF. Returns False if map not yet published."""
        try:
            tf = self.tf_buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            self.rx   = tf.transform.translation.x
            self.ry   = tf.transform.translation.y
            q         = tf.transform.rotation
            self.ryaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return True
        except TransformException:
            return False

    def _scan_cb(self, msg: LaserScan):
        """Project laser hits into map frame and store as obstacle cloud."""
        self.scan_ok = True
        try:
            tf = self.tf_buf.lookup_transform(
                'map', msg.header.frame_id, rclpy.time.Time())
        except TransformException:
            return

        tx   = tf.transform.translation.x
        ty   = tf.transform.translation.y
        q    = tf.transform.rotation
        yaw  = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cy, sy = math.cos(yaw), math.sin(yaw)

        pts = []
        a   = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                lx = r * math.cos(a)
                ly = r * math.sin(a)
                pts.append([tx + lx * cy - ly * sy,
                             ty + lx * sy + ly * cy])
            a += msg.angle_increment

        self.obstacles = (np.array(pts, dtype=np.float32)
                          if pts else np.zeros((0, 2), dtype=np.float32))

    # ================================================================
    # Main control loop  (10 Hz)
    # ================================================================

    def _loop(self):
        self._tick += 1
        now = time.time()

        # Get robot pose in map frame. False = SLAM not up yet (map frame missing).
        pose_ok = self._update_pose()

        # ── WAITING FOR SENSORS ──────────────────────────────────────
        if self.state == self.S_WAIT:
            all_ready = self.scan_ok and pose_ok
            if all_ready:
                if now - self.node_start >= self.startup_delay:
                    self.get_logger().info('[BubbleBand] All ready → requesting global plan...')
                    self._request_plan()
                elif self._tick % 30 == 0:
                    remaining = self.startup_delay - (now - self.node_start)
                    self.get_logger().info(
                        f'[BubbleBand] Startup delay: {remaining:.1f}s remaining...')
            elif self._tick % 30 == 0:
                missing = []
                if not self.scan_ok: missing.append('/scan')
                if not pose_ok:      missing.append('map->base_footprint TF (SLAM not ready)')
                self.get_logger().info(f'[BubbleBand] Waiting for: {", ".join(missing)}')

        # ── PLANNING ─────────────────────────────────────────────────
        elif self.state == self.S_PLAN:
            if self._tick % 50 == 0:
                self.get_logger().info('[BubbleBand] Waiting for global plan...')

        # ── EXECUTING ────────────────────────────────────────────────
        elif self.state == self.S_EXEC:
            if not self.band:
                self.state = self.S_WAIT
                return

            # If TF temporarily lost, hold position and wait — don't crash
            if not pose_ok:
                if self._tick % 30 == 0:
                    self.get_logger().warn('[BubbleBand] Lost map TF — holding position...')
                return

            # Goal reached?
            d_goal = math.hypot(self.goal_x - self.rx, self.goal_y - self.ry)
            if d_goal < self.goal_tol:
                self._stop()
                self.state = self.S_REACHED
                self.get_logger().info(
                    '\n[BubbleBand] *** GOAL REACHED — Robot has arrived at the EXIT! ***\n')
                return

            # Periodic replan as SLAM updates the map
            if not self._planning and (now - self.last_plan_time > self.replan_ivl):
                self._request_plan()
                return

            # Deform the band with elastic + repulsion forces
            self.band = self._deform(self.band)

            # Drive toward the lookahead bubble
            self._drive()
            self._publish_markers()

            if self._tick % 30 == 0:
                self.get_logger().info(
                    f'[BubbleBand] Navigating | dist_goal={d_goal:.2f}m | '
                    f'band_size={len(self.band)} | '
                    f'pos=({self.rx:.2f},{self.ry:.2f})')

        # ── REACHED ──────────────────────────────────────────────────
        elif self.state == self.S_REACHED:
            self._stop()

        # ── RECOVERY ─────────────────────────────────────────────────
        elif self.state == self.S_RECOVER:
            if now - self.recover_start > 4.0:
                self.get_logger().info('[BubbleBand] Recovery done → replanning...')
                self.state = self.S_WAIT
                self.node_start = now
            else:
                t = Twist()
                t.angular.z = 1.0   # spin in place
                self.cmd_pub.publish(t)

    # ================================================================
    # Global path planning
    # ================================================================

    def _request_plan(self):
        if self._planning:
            return
        if not self._plan_ac.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('[BubbleBand] Planner server not ready yet.')
            return

        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal.header.frame_id    = 'map'
        goal_msg.goal.header.stamp       = rclpy.time.Time().to_msg()  # time=0 → use latest TF
        goal_msg.goal.pose.position.x    = self.goal_x
        goal_msg.goal.pose.position.y    = self.goal_y
        goal_msg.goal.pose.position.z    = 0.0
        goal_msg.goal.pose.orientation.w = 1.0
        goal_msg.use_start               = False   # planner uses current robot pose

        self._planning = True
        self.state     = self.S_PLAN
        f = self._plan_ac.send_goal_async(goal_msg)
        f.add_done_callback(self._plan_goal_cb)

    def _plan_goal_cb(self, future):
        handle = future.result()
        if not handle or not handle.accepted:
            self.get_logger().warn('[BubbleBand] Plan request rejected — retrying...')
            self._planning = False
            self.state     = self.S_WAIT
            return
        handle.get_result_async().add_done_callback(self._plan_result_cb)

    def _plan_result_cb(self, future):
        self._planning = False
        try:
            path: Path = future.result().result.path
        except Exception as exc:
            self.get_logger().error(f'[BubbleBand] Plan result error: {exc}')
            self.state = self.S_WAIT
            return

        if len(path.poses) < 2:
            self.get_logger().warn('[BubbleBand] Planner returned empty path — retrying...')
            self.state = self.S_WAIT
            return

        self.band           = self._build_band(path)
        self.last_plan_time = time.time()
        self.state          = self.S_EXEC
        self.get_logger().info(
            f'[BubbleBand] Band built: {len(self.band)} bubbles | '
            f'path has {len(path.poses)} waypoints')

    # ================================================================
    # Bubble Band algorithm
    # ================================================================

    def _clearance(self, x: float, y: float) -> float:
        """Minimum Euclidean distance from (x,y) to any obstacle point."""
        if len(self.obstacles) == 0:
            return self.safety_r + 0.30  # no data: give a small bubble, not an infinite one
        d = np.hypot(self.obstacles[:, 0] - x, self.obstacles[:, 1] - y)
        return float(np.min(d))

    def _bubble_r(self, x: float, y: float) -> float:
        """Free-space bubble radius at (x,y): clearance minus safety radius."""
        return max(0.0, self._clearance(x, y) - self.safety_r)

    def _build_band(self, path: Path) -> List[Bubble]:
        """Subsample global path into a bubble sequence."""
        poses = path.poses
        step  = max(1, len(poses) // self.max_bubbles)
        band: List[Bubble] = []
        for i in range(0, len(poses), step):
            x = poses[i].pose.position.x
            y = poses[i].pose.position.y
            band.append(Bubble(x, y, self._bubble_r(x, y)))
        # Always include the goal pose at the end
        gx = poses[-1].pose.position.x
        gy = poses[-1].pose.position.y
        if not band or math.hypot(band[-1].x - gx, band[-1].y - gy) > 0.05:
            band.append(Bubble(gx, gy, self._bubble_r(gx, gy)))
        return band

    def _deform(self, band: List[Bubble]) -> List[Bubble]:
        """
        Apply elastic internal forces and obstacle repulsion forces to
        each non-endpoint bubble for `deform_iters` iterations.

        Internal force (Hooke's law):  pulls bubble toward its neighbors.
        External force (Khatib potential): repels bubble away from obstacles.
        """
        if len(band) < 3:
            return band

        for _ in range(self.deform_iters):
            new_xy = [(b.x, b.y) for b in band]

            for i in range(1, len(band) - 1):
                bx, by = band[i].x, band[i].y

                # Internal elastic force: harmonic spring to neighbors
                fi_x = self.elastic_k * ((band[i-1].x - bx) + (band[i+1].x - bx))
                fi_y = self.elastic_k * ((band[i-1].y - by) + (band[i+1].y - by))

                # External repulsion using Khatib's artificial potential field
                fe_x = fe_y = 0.0
                if len(self.obstacles) > 0:
                    dv  = np.array([bx, by], dtype=np.float32) - self.obstacles
                    d   = np.hypot(dv[:, 0], dv[:, 1])
                    msk = (d > 1e-6) & (d < self.influence_r)
                    if msk.any():
                        dm  = d[msk]
                        dvm = dv[msk]
                        # Khatib gradient: k*(1/d - 1/d_inf) * (1/d^2) * unit_vec
                        mag  = self.repulsion_k * (1.0 / dm - 1.0 / self.influence_r) / (dm * dm)
                        fe_x = float(np.sum(mag * dvm[:, 0] / dm))
                        fe_y = float(np.sum(mag * dvm[:, 1] / dm))

                # Combine forces and clamp step size
                dx, dy = fi_x + fe_x, fi_y + fe_y
                norm   = math.hypot(dx, dy)
                if norm > self.max_move:
                    dx *= self.max_move / norm
                    dy *= self.max_move / norm

                new_xy[i] = (bx + dx, by + dy)

            # Apply new positions and update radii
            for i in range(1, len(band) - 1):
                band[i].x, band[i].y = new_xy[i]
                band[i].radius        = self._bubble_r(band[i].x, band[i].y)

            # Maintain topological connectivity
            band = self._relink(band)

        return band

    def _linked(self, a: Bubble, b: Bubble) -> bool:
        """Two bubbles are connected when their circles overlap (or touch)."""
        return math.hypot(a.x - b.x, a.y - b.y) < (a.radius + b.radius + 0.02)

    def _relink(self, band: List[Bubble]) -> List[Bubble]:
        """
        Maintain band connectivity:
        - Insert midpoint bubbles between disconnected neighbours.
        - Prune bubbles that are redundant (neighbours still connected).
        """
        # ── Insert pass ─────────────────────────────────────────────
        out = [band[0]]
        for curr in band[1:]:
            depth = 0
            while not self._linked(out[-1], curr) and depth < 10:
                mx = (out[-1].x + curr.x) * 0.5
                my = (out[-1].y + curr.y) * 0.5
                out.append(Bubble(mx, my, self._bubble_r(mx, my)))
                depth += 1
            out.append(curr)

        # ── Prune pass ──────────────────────────────────────────────
        if len(out) > 3:
            pruned = [out[0]]
            i = 1
            while i < len(out) - 1:
                if self._linked(pruned[-1], out[i + 1]):
                    i += 1  # skip out[i]: prev and next are still connected
                else:
                    pruned.append(out[i])
                    i += 1
            pruned.append(out[-1])
            out = pruned

        return out[:self.max_bubbles]

    # ================================================================
    # Path following
    # ================================================================

    def _drive(self):
        """Steer toward the first bubble that is ≥ lookahead_distance ahead."""
        target: Optional[Bubble] = self.band[-1]  # default: goal bubble
        for b in self.band:
            if math.hypot(b.x - self.rx, b.y - self.ry) >= self.lookahead_d:
                target = b
                break

        dx    = target.x - self.rx
        dy    = target.y - self.ry
        dist  = math.hypot(dx, dy)
        t_ang = math.atan2(dy, dx)
        a_err = self._norm_angle(t_ang - self.ryaw)

        # Scale down linear velocity when turning or near obstacles
        ang_factor = max(0.05, 1.0 - abs(a_err) / (math.pi * 0.55))
        clr_factor = min(1.0, max(0.10, target.radius / (self.safety_r * 1.5)))

        lin = min(self.max_lin, self.lin_kp * dist) * ang_factor * clr_factor
        ang = float(np.clip(self.ang_kp * a_err, -self.max_ang, self.max_ang))

        t = Twist()
        t.linear.x  = max(0.0, lin)
        t.angular.z = ang
        self.cmd_pub.publish(t)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    # ================================================================
    # Visualization
    # ================================================================

    def _publish_markers(self):
        """Publish each bubble as a semi-transparent cylinder in RViz."""
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, b in enumerate(self.band):
            m             = Marker()
            m.header.frame_id = 'map'
            m.header.stamp    = now
            m.ns              = 'bubbles'
            m.id              = i
            m.type            = Marker.CYLINDER
            m.action          = Marker.ADD
            m.pose.position.x = b.x
            m.pose.position.y = b.y
            m.pose.position.z = 0.25
            m.pose.orientation.w = 1.0
            r         = max(0.05, b.radius)
            m.scale.x = r * 2.0
            m.scale.y = r * 2.0
            m.scale.z = 0.04
            # Green = safe clearance, Red = tight clearance
            ratio     = min(1.0, b.radius / max(0.01, self.safety_r * 2.0))
            m.color.r = 1.0 - ratio
            m.color.g = ratio
            m.color.b = 0.2
            m.color.a = 0.35
            arr.markers.append(m)

        # Delete stale markers from previous longer bands
        for i in range(len(self.band), self.max_bubbles + 10):
            m             = Marker()
            m.header.frame_id = 'map'
            m.header.stamp    = now
            m.ns              = 'bubbles'
            m.id              = i
            m.action          = Marker.DELETE
            arr.markers.append(m)

        self.marker_pub.publish(arr)

    @staticmethod
    def _norm_angle(a: float) -> float:
        while a >  math.pi: a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node   = BubbleBandController()
    exec_  = MultiThreadedExecutor()
    exec_.add_node(node)
    try:
        exec_.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
