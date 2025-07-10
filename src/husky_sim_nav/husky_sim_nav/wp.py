#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener, TransformException
from geographiclib.geodesic import Geodesic
import math
import time


class GPSWaypointFollower(Node):
    def __init__(self):
        super().__init__('gps_waypoint_follower')
        self._client = ActionClient(self, NavigateThroughPoses, '/a200_0000/navigate_through_poses')

        # TF2 listener setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def check_tf(self, target_frame, source_frame):
        self.get_logger().info(f"Waiting for TF: {target_frame} ← {source_frame}")
        while rclpy.ok():
            if self.tf_buffer.can_transform(target_frame, source_frame, rclpy.time.Time()):
                self.get_logger().info("TF is available.")
                break
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.1)

    def send_goal(self, gps_waypoints, origin_lat, origin_lon):
        self.get_logger().info('Waiting for action server...')
        self._client.wait_for_server()
        self.check_tf('map', 'base_link')

        poses = [self.gps_to_pose(lat, lon, origin_lat, origin_lon) for lat, lon in gps_waypoints]

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = poses
        goal_msg.behavior_tree = ''  # Use default BT or leave blank

        self.get_logger().info(f'Sending {len(poses)} converted GPS waypoints...')
        send_goal_future = self._client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal was rejected by server.')
            return

        self.get_logger().info('Goal accepted, waiting for result...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        result = result_future.result().result
        self.get_logger().info(f'Navigation completed with status: {result.error_code}')

    def gps_to_pose(self, lat, lon, origin_lat, origin_lon):
        geo = Geodesic.WGS84.Inverse(origin_lat, origin_lon, lat, lon)

        x = geo['s12'] * math.cos(math.radians(geo['azi1']))
        y = geo['s12'] * math.sin(math.radians(geo['azi1']))

        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0  # Simple forward orientation

        return pose 


def main():
    rclpy.init()
    
    node = GPSWaypointFollower()

    # === Replace with your actual origin (datum) ===
    origin_lat = 37.123456
    origin_lon = -120.654321

    # === Replace with your actual GPS waypoints ===
    gps_waypoints = [
        (37.123800, -120.654500),
        (37.123850, -120.654600),
        (37.123900, -120.654700),
    ]

    node.send_goal(gps_waypoints, origin_lat, origin_lon)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
