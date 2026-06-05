#!/usr/bin/env python3
"""
Artificial Potential Field (APF) navigation controller.

Replaces the bubble-band + Nav2 global-planner stack with a single
reactive controller that needs only:
  - SLAM pose  (map → base_footprint TF from slam_toolbox)
  - LiDAR scan (/scan from scan_frame_fixer)

Forces at each tick:
  F_att = k_att × unit(goal − robot_pos)        — always pulls toward goal
  F_rep = Σ Khatib potentials from scan hits     — pushes away from obstacles

Net force → desired heading → cmd_vel

The attractive force is constant-magnitude (unit vector × k_att), so the robot
never stops pulling toward the goal no matter how far away it is.
Repulsive forces deflect the robot around obstacles; when a wall blocks the
direct path, the robot slides along it until the path clears.

Recovery: if the robot makes less than stuck_threshold metres of progress in
stuck_timeout seconds, it spins in place for 5 s to escape a local pocket.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import tf2_ros
from tf2_ros import TransformException


class APFController(Node):

    S_WAIT    = 'WAITING'
    S_DRIVE   = 'DRIVING'
    S_RECOVER = 'RECOVERING'
    S_DONE    = 'DONE'

    def __init__(self):
        super().__init__('apf_controller')

        # ── Parameters ──────────────────────────────────────────────
        self.declare_parameter('goal_x',          8.0)   # map frame (~exit, 8 m from SLAM origin)
        self.declare_parameter('goal_y',          0.0)
        self.declare_parameter('goal_tolerance',  0.6)   # m — success radius
        self.declare_parameter('k_att',           0.8)   # attractive force gain
        self.declare_parameter('k_rep',           0.8)   # repulsive force gain
        self.declare_parameter('k_tang',          2.5)   # tangential bypass gain
        self.declare_parameter('d_influence',     1.0)   # obstacle influence radius (m)
        self.declare_parameter('d_safe',          0.33)  # danger zone radius (m) — slow down
        self.declare_parameter('max_linear_vel',  0.30)  # m/s
        self.declare_parameter('max_angular_vel', 1.50)  # rad/s
        self.declare_parameter('angular_kp',      2.20)
        self.declare_parameter('startup_delay',   10.0)  # s — wait for SLAM to warm up
        self.declare_parameter('stuck_timeout',   7.0)   # s — progress check window
        self.declare_parameter('stuck_threshold', 0.15)  # m — min progress per window

        p = self.get_parameter
        self.goal_x        = p('goal_x').value
        self.goal_y        = p('goal_y').value
        self.goal_tol      = p('goal_tolerance').value
        self.k_att         = p('k_att').value
        self.k_rep         = p('k_rep').value
        self.k_tang        = p('k_tang').value
        self.d_inf         = p('d_influence').value
        self.d_safe        = p('d_safe').value
        self.max_lin       = p('max_linear_vel').value
        self.max_ang       = p('max_angular_vel').value
        self.ang_kp        = p('angular_kp').value
        self.startup_delay = p('startup_delay').value
        self.stuck_timeout = p('stuck_timeout').value
        self.stuck_thresh  = p('stuck_threshold').value

        # ── State ───────────────────────────────────────────────────
        self.state      = self.S_WAIT
        self.rx = self.ry = self.ryaw = 0.0
        self.scan_ok    = False
        self.obstacles  = np.zeros((0, 2), dtype=np.float32)
        self.node_start       = time.time()
        self.stuck_check_time = time.time()
        self.stuck_check_pos  = (0.0, 0.0)
        self.stuck_check_dist = math.hypot(self.goal_x, self.goal_y)  # dist to goal at last check
        self.recover_start    = 0.0
        self._tick = 0

        # ── TF2 ─────────────────────────────────────────────────────
        self.tf_buf = tf2_ros.Buffer()
        self.tf_ls  = tf2_ros.TransformListener(self.tf_buf, self)

        # ── Comms ────────────────────────────────────────────────────
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb,
                                 qos_profile_sensor_data)
        self.create_timer(0.10, self._loop)

        self.get_logger().info(
            f'[APF] Controller ready. Goal: ({self.goal_x:.1f}, {self.goal_y:.1f}) '
            f'in SLAM map frame')

    # ================================================================
    # Sensor callbacks
    # ================================================================

    def _update_pose(self) -> bool:
        try:
            tf = self.tf_buf.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
            self.rx   = tf.transform.translation.x
            self.ry   = tf.transform.translation.y
            q         = tf.transform.rotation
            self.ryaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return True
        except TransformException:
            return False

    def _scan_cb(self, msg: LaserScan):
        self.scan_ok = True
        try:
            tf = self.tf_buf.lookup_transform(
                'map', msg.header.frame_id, rclpy.time.Time())
        except TransformException:
            return

        tx  = tf.transform.translation.x
        ty  = tf.transform.translation.y
        q   = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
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
    # APF computation
    # ================================================================

    def _compute_apf(self):
        """Return net APF force (fx, fy) in the map frame."""
        # Attractive: constant-magnitude pull toward goal
        dx_g   = self.goal_x - self.rx
        dy_g   = self.goal_y - self.ry
        d_goal = math.hypot(dx_g, dy_g)
        if d_goal < 0.01:
            return 0.0, 0.0
        ux_g = dx_g / d_goal
        uy_g = dy_g / d_goal
        fx = self.k_att * ux_g
        fy = self.k_att * uy_g

        # Repulsive + tangential bypass from each scan hit inside d_influence
        if len(self.obstacles) > 0:
            dv  = np.array([self.rx, self.ry], dtype=np.float32) - self.obstacles
            d   = np.hypot(dv[:, 0], dv[:, 1]).clip(min=0.01)
            msk = d < self.d_inf
            if msk.any():
                dm   = d[msk]
                dvm  = dv[msk]
                mag  = self.k_rep * (1.0 / dm - 1.0 / self.d_inf) / (dm * dm)

                # Radial repulsion (away from obstacle)
                ux_r = dvm[:, 0] / dm
                uy_r = dvm[:, 1] / dm
                fx  += float(np.sum(mag * ux_r))
                fy  += float(np.sum(mag * uy_r))

                # Tangential bypass: when an obstacle blocks the goal direction,
                # add a force perpendicular to the repulsion, along the goal side.
                # dot(rep, goal) < 0  →  obstacle is in the goal direction (blocking)
                # tang = goal_unit − (goal·rep_unit)×rep_unit  (goal projected ⊥ to rep)
                # This steers the robot around the obstacle instead of orbiting it.
                dot_rg  = ux_r * ux_g + uy_r * uy_g
                block   = np.clip(-dot_rg, 0.0, 1.0)   # 0 = behind, 1 = directly blocking
                tang_x  = ux_g - dot_rg * ux_r
                tang_y  = uy_g - dot_rg * uy_r
                fx += float(np.sum(mag * self.k_tang * block * tang_x))
                fy += float(np.sum(mag * self.k_tang * block * tang_y))

        return fx, fy

    def _min_clearance(self) -> float:
        if len(self.obstacles) == 0:
            return 5.0
        d = np.hypot(self.obstacles[:, 0] - self.rx,
                     self.obstacles[:, 1] - self.ry)
        return float(np.min(d))

    # ================================================================
    # Main control loop  (10 Hz, wall clock — no use_sim_time)
    # ================================================================

    def _loop(self):
        self._tick += 1
        now      = time.time()
        pose_ok  = self._update_pose()

        # ── WAIT ──────────────────────────────────────────────────────
        if self.state == self.S_WAIT:
            ready = self.scan_ok and pose_ok
            if ready and (now - self.node_start >= self.startup_delay):
                self.state            = self.S_DRIVE
                self.stuck_check_time = now
                self.stuck_check_pos  = (self.rx, self.ry)
                self.stuck_check_dist = math.hypot(self.goal_x - self.rx, self.goal_y - self.ry)
                self.get_logger().info('[APF] All sensors ready — starting navigation')
                return
            if self._tick % 30 == 0:
                missing = []
                if not self.scan_ok: missing.append('/scan')
                if not pose_ok:      missing.append('map TF')
                if missing:
                    self.get_logger().info(f'[APF] Waiting for: {", ".join(missing)}')
                else:
                    rem = self.startup_delay - (now - self.node_start)
                    self.get_logger().info(f'[APF] Startup delay: {rem:.1f}s')

        # ── DRIVE ─────────────────────────────────────────────────────
        elif self.state == self.S_DRIVE:
            if not pose_ok:
                self._stop()
                return

            d_goal = math.hypot(self.goal_x - self.rx, self.goal_y - self.ry)
            if d_goal < self.goal_tol:
                self._stop()
                self.state = self.S_DONE
                self.get_logger().info(
                    '\n[APF] *** GOAL REACHED — Robot arrived at EXIT! ***\n')
                return

            # Stuck detection — measures progress toward the GOAL, not just movement.
            # A robot orbiting an obstacle keeps moving (old check passes) but never
            # gets closer to the goal (new check catches it).
            if now - self.stuck_check_time > self.stuck_timeout:
                d_goal_now    = math.hypot(self.goal_x - self.rx, self.goal_y - self.ry)
                goal_progress = self.stuck_check_dist - d_goal_now  # positive = closer
                if goal_progress < self.stuck_thresh:
                    self.get_logger().warn(
                        f'[APF] Orbit/stuck detected! goal progress={goal_progress:.2f}m '
                        f'in {self.stuck_timeout:.0f}s — spinning to escape')
                    self.state         = self.S_RECOVER
                    self.recover_start = now
                    return
                self.stuck_check_time = now
                self.stuck_check_pos  = (self.rx, self.ry)
                self.stuck_check_dist = d_goal_now

            fx, fy  = self._compute_apf()
            f_mag   = math.hypot(fx, fy)
            if f_mag < 0.01:
                self._stop()
                return

            desired  = math.atan2(fy, fx)
            a_err    = self._wrap(desired - self.ryaw)
            clr      = self._min_clearance()

            # cos(a_err): 1.0 when aligned, 0.0 at 90°, negative (→ 0) beyond.
            # Robot rotates in place when misaligned ≥ 90° instead of arcing sideways.
            ang_scale = max(0.0, math.cos(a_err))
            clr_scale = float(np.clip((clr - self.d_safe) / self.d_safe, 0.1, 1.0))

            lin = min(self.max_lin, f_mag * 0.4) * ang_scale * clr_scale
            ang = float(np.clip(self.ang_kp * a_err, -self.max_ang, self.max_ang))

            t = Twist()
            t.linear.x  = lin
            t.angular.z = ang
            self.cmd_pub.publish(t)

            if self._tick % 30 == 0:
                self.get_logger().info(
                    f'[APF] dist={d_goal:.2f}m | '
                    f'force=({fx:.2f},{fy:.2f}) | '
                    f'clr={clr:.2f}m | '
                    f'pos=({self.rx:.2f},{self.ry:.2f})')

        # ── RECOVER ───────────────────────────────────────────────────
        elif self.state == self.S_RECOVER:
            if now - self.recover_start > 5.0:
                self.get_logger().info('[APF] Recovery done — resuming')
                self.state            = self.S_DRIVE
                self.stuck_check_time = now
                self.stuck_check_pos  = (self.rx, self.ry)
                self.stuck_check_dist = math.hypot(self.goal_x - self.rx, self.goal_y - self.ry)
            else:
                t = Twist()
                t.angular.z = 1.2
                self.cmd_pub.publish(t)

        # ── DONE ──────────────────────────────────────────────────────
        elif self.state == self.S_DONE:
            self._stop()

    def _stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def _wrap(a: float) -> float:
        while a >  math.pi: a -= 2.0 * math.pi
        while a < -math.pi: a += 2.0 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = APFController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
