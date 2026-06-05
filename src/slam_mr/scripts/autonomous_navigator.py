#!/usr/bin/env python3
"""
Nav2 waypoint sequencer for the S-maze.

Sends waypoints in order. Each waypoint is close enough to be within the
current SLAM costmap. As the robot moves, the map grows and the next waypoint
becomes reachable.

Map frame origin ≈ robot spawn (world -4, 0).
  Barrier 1 at map x≈2.5  (gap at y > +0.5)
  Barrier 2 at map x≈5.5  (gap at y < -0.5)
  Exit pillars at map x≈8.0
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


class AutonomousNavigator(Node):

    WAYPOINTS = [
        (2.5,  1.2),   # approach barrier 1 gap (gap opens at y > 0.5)
        (4.0,  0.8),   # through barrier 1 gap, mid-corridor
        (5.5, -1.2),   # approach barrier 2 gap (gap opens at y < -0.5)
        (8.0,  0.0),   # exit
    ]

    def __init__(self):
        super().__init__('autonomous_navigator')
        self._ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._idx = 0
        self._busy = False
        self._retry_timer = None
        self.get_logger().info('[Nav] Waiting for Nav2 action server...')
        self._poll = self.create_timer(1.0, self._check_server)

    # ── startup ────────────────────────────────────────────────────────

    def _check_server(self):
        if not self._ac.wait_for_server(timeout_sec=0.5):
            return
        self._poll.cancel()
        self.get_logger().info('[Nav] Nav2 ready — starting waypoint sequence')
        self._send_next()

    # ── goal sending ───────────────────────────────────────────────────

    def _send_next(self):
        if self._busy:
            return
        if self._idx >= len(self.WAYPOINTS):
            self.get_logger().info('[Nav] *** All waypoints done — robot at EXIT! ***')
            return

        x, y = self.WAYPOINTS[self._idx]
        self.get_logger().info(
            f'[Nav] Waypoint {self._idx + 1}/{len(self.WAYPOINTS)}: ({x:.1f}, {y:.1f})')

        self._busy = True
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id    = 'map'
        goal.pose.header.stamp       = self.get_clock().now().to_msg()
        goal.pose.pose.position.x    = x
        goal.pose.pose.position.y    = y
        goal.pose.pose.orientation.w = 1.0

        f = self._ac.send_goal_async(goal, feedback_callback=self._on_feedback)
        f.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('[Nav] Goal rejected — map not ready yet, retrying in 4s...')
            self._busy = False
            self._schedule_retry(4.0)
            return
        self.get_logger().info(f'[Nav] Waypoint {self._idx + 1} accepted')
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, feedback_msg):
        dist = feedback_msg.feedback.distance_remaining
        self.get_logger().info(
            f'[Nav] WP{self._idx + 1}: {dist:.2f} m remaining',
            throttle_duration_sec=3.0)

    def _on_result(self, future):
        self._busy = False
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'[Nav] Waypoint {self._idx + 1} reached!')
            self._idx += 1
            self._send_next()

        elif status == GoalStatus.STATUS_ABORTED:
            # Planning failed — goal is likely still off the costmap edge.
            # Wait for SLAM to expand the map, then retry same waypoint.
            self.get_logger().warn(
                f'[Nav] WP{self._idx + 1} aborted (planner failed) '
                '— waiting 4s for map to expand...')
            self._schedule_retry(4.0)

        else:
            self.get_logger().warn(
                f'[Nav] WP{self._idx + 1} status={status} — retrying in 4s...')
            self._schedule_retry(4.0)

    # ── helpers ────────────────────────────────────────────────────────

    def _schedule_retry(self, delay: float):
        if self._retry_timer is not None:
            self._retry_timer.cancel()
        self._retry_timer = self.create_timer(delay, self._retry_cb)

    def _retry_cb(self):
        self._retry_timer.cancel()
        self._retry_timer = None
        self._send_next()


def main(args=None):
    rclpy.init(args=args)
    node = AutonomousNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
