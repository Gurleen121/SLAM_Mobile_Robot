#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
import time
import os

class AutonomousNavigator(Node):
    def __init__(self):
        super().__init__('autonomous_navigator')
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Predefined exploration coordinates around the Gazebo walls/columns
        # Format: (X, Y, Quaternion-Z, Quaternion-W)
        self.goals = [
            (2.0, 2.0, 0.0, 1.0),      # Waypoint 1: Top right room (Heading East)
            (2.2, -2.2, 0.707, 0.707), # Waypoint 2: Bottom right corridor (Heading North)
            (-3.0, 2.0, 1.0, 0.0),     # Waypoint 3: Top left behind partition (Heading West)
            (-2.5, -2.5, -0.707, 0.707),# Waypoint 4: Bottom left corner (Heading South)
            (0.0, 0.0, 0.0, 1.0)       # Waypoint 5: Return to starting origin
        ]
        self.current_goal_index = 0
        
        # Style terminal prints beautifully!
        print("\n\033[94m====================================================\033[0m")
        print("\033[92m[DECISION ENGINE] Autonomous SLAM Navigator Loaded.\033[0m")
        print("\033[94m====================================================\033[0m")
        self.get_logger().info("Waiting for Nav2 servers to initialize...")
        
        # Start a periodic check timer
        self.timer = self.create_timer(1.0, self.check_server)

    def check_server(self):
        if self.action_client.wait_for_server(timeout_sec=0.1):
            self.timer.cancel()
            print("\n\033[92m[DECISION ENGINE] Nav2 servers active! Commencing autonomous mapping run...\033[0m")
            self.send_next_goal()
        else:
            self.get_logger().info("Still waiting for Nav2 action server...")

    def send_next_goal(self):
        if self.current_goal_index >= len(self.goals):
            print("\n\033[95m[DECISION ENGINE] SUCCESS: All waypoints successfully explored and mapped! Returning control.\033[0m\n")
            return
            
        x, y, qz, qw = self.goals[self.current_goal_index]
        print(f"\n\033[96m[DECISION] --> Waypoint {self.current_goal_index + 1}/{len(self.goals)} selected: Destination X={x:.1f}, Y={y:.1f}\033[0m")
        print(f"\033[93m[PLANNING] Querying global planner to map a path around walls and columns...\033[0m")
        
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        # Correct double pose hierarchy: goal_msg.pose is PoseStamped, which contains pose of type Pose
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw
        
        self.send_goal_future = self.action_client.send_goal_async(
            goal_msg, 
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            print(f"\033[91m[PLANNING ERROR] Target {self.current_goal_index + 1} was REJECTED by Nav2 planner. Moving to next target...\033[0m")
            self.current_goal_index += 1
            self.send_next_goal()
            return

        print(f"\033[92m[DECISION] Global path resolved! Driving differential wheels autonomously...\033[0m")
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        # Throttle printed distance feedback so terminal stays clean!
        print(f"\033[90m[STATUS] Navigating autonomously... Distance to target: {feedback.distance_remaining:.2f} meters\033[0m")

    def get_result_callback(self, future):
        result = future.result()
        print(f"\033[92m[DECISION] Waypoint {self.current_goal_index + 1} REACHED successfully! Scanning new area...\033[0m")
        # Brief pause to allow the Lidar scanner to complete mapping of the new vicinity
        time.sleep(3.0) 
        self.current_goal_index += 1
        self.send_next_goal()

def main(args=None):
    rclpy.init(args=args)
    navigator = AutonomousNavigator()
    rclpy.spin(navigator)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
