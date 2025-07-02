import os
import sys

import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory

from spot_interfaces.action import MoveToRelativeLocation
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from .network_interface import NetworkInterface
from .mission_decoder import MissionDecoder
from .behavior_tree import BehaviorTree
from .tasking import (
    TaskLeaf,
    MoveToRelativeLocationLeaf,
    ActionType,
)


NODE_NAME: str = "spot_mission_interface"


class MissionInterface(Node):
    def __init__(self):
        super().__init__(NODE_NAME)

        self.declare_parameters(
            namespace="",
            parameters=[ 
                ("config", get_package_share_directory("mission_interface") + "/config/husky.yaml"),
                ("initial_x", 0.0),
                ("initial_y", 0.0),
                ("initial_z", 0.0),
                ("initial_roll", 0.0),
                ("initial_pitch", 0.0),
                ("initial_yaw", 0.0),
            ] 
        )

        self.config: str = (
            self.get_parameter("config").get_parameter_value().string_value
        )

        with open(self.config, "r") as file:
            config_yaml: yaml.Node = yaml.safe_load(file)

        # logging GPT output folder
        self.log_directory: str = config_yaml["log_directory"]
        rclpy.logging.set_logger_level(
            NODE_NAME, rclpy.logging.LoggingSeverity(config_yaml["logging"])
        )
        # decoder object
        self.decoder: MissionDecoder = MissionDecoder(
            config_yaml["schema"], self.get_logger()
        )
        # behavior tree object
        self.behavior_tree: BehaviorTree | None = None

        self._configure_network(config_yaml["host"], config_yaml["port"])

        # Nav2 action client for relative location movement  
        self.nav2_navigate_client: ActionClient = ActionClient(
            self, NavigateToPose, "/a200_0000/navigate_to_pose"
        )

        # Subscriber for current robot pose from odometry
        self.odom_subscriber = self.create_subscription(
            Odometry,
            "/a200_0000/platform/odom",
            self._odom_callback,
            10
        )

        # Publisher for initial pose to nav2/AMCL
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            "/a200_0000/initialpose",
            10
        )

        # Track latest odometry data
        self.latest_odom = None

        # Initialize current pose for fallback when no odometry available
        self.current_pose = {
            'x': 0.0,
            'y': 0.0,
            'z': 0.0,
            'roll': 0.0,
            'pitch': 0.0,
            'yaw': 0.0
        }

        # Publish initial pose on startup
        initial_x = self.get_parameter("initial_x").get_parameter_value().double_value
        initial_y = self.get_parameter("initial_y").get_parameter_value().double_value
        initial_z = self.get_parameter("initial_z").get_parameter_value().double_value
        initial_roll = self.get_parameter("initial_roll").get_parameter_value().double_value
        initial_pitch = self.get_parameter("initial_pitch").get_parameter_value().double_value
        initial_yaw = self.get_parameter("initial_yaw").get_parameter_value().double_value
        
        self._publish_initial_pose(initial_x, initial_y, initial_z, initial_roll, initial_pitch, initial_yaw)

        self.action_callback_map: dict = {
            "moveToRelativeLocation": self._send_nav2_relative_goal,
        }

        # Mission execution loop - restart TCP socket after each successful mission
        while True:
            self.nic.init_socket()
            ret: bool = self.run()
            self.nic.close_socket()
            
            if ret is True:
                self.get_logger().info("Mission completed successfully. Restarting TCP socket for next mission...")
                # Continue the loop to wait for the next mission
            else:
                self.get_logger().error("Mission failed. Exiting...")
                break

        # raise SystemExit

    def run(self) -> bool:
        bytes_received, temp_xml_path = self.nic.receive_file()
        if bytes_received == 0:
            self.get_logger().warn("No mission plan was received over TCP...")
            return False

        ret, e = self.decoder.validate_output(temp_xml_path)
        if ret:
            self.behavior_tree = self.decoder.decode_xml_mp(temp_xml_path)
        else:
            self.get_logger().error(e)

        if self.behavior_tree is None:
            self.get_logger().error(f"Empty behavior tree...")
        else:
            # if there is at least one task in the tree
            if self.behavior_tree.task_root is not None:
                # TODO: update this with a custom message that has a list of waypoints and robot actions
                self.get_logger().debug("Mission plan received successfully...")
                # self.behavior_tree.__repr__()
                ret = self._execute_tasks(self.behavior_tree.task_root)
            # if you actually didn't receive anything
            else:
                os.remove(temp_xml_path)
                self.get_logger().error("Mission plan not received...")
                return False

        return ret

    def _configure_network(self, host: str, port: int) -> None:
        self.nic: NetworkInterface = NetworkInterface(
            self.get_logger(), self.log_directory, host, port
        )

    def _publish_initial_pose(self, x: float = 0.0, y: float = 0.0, z: float = 0.0, 
                             roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0):
        """
        Publish initial pose to nav2/AMCL for localization.
        This is the Python equivalent of the ros2 topic pub command.
        Publishes multiple times to ensure AMCL receives it.
        
        Args:
            x, y, z: Position coordinates (default: 0.0, 0.0, 0.0)
            roll, pitch, yaw: Orientation in radians (default: 0.0, 0.0, 0.0)
        """
        # Create PoseWithCovarianceStamped message
        initial_pose = PoseWithCovarianceStamped()
        
        # Set header
        initial_pose.header.frame_id = "map"
        
        # Set position
        initial_pose.pose.pose.position.x = x
        initial_pose.pose.pose.position.y = y
        initial_pose.pose.pose.position.z = z
        
        # Convert euler angles to quaternion using existing function from tasking
        from .tasking import MoveToGPSLocationLeaf
        qx, qy, qz, qw = MoveToGPSLocationLeaf.quaternion_from_euler(roll, pitch, yaw)
        
        initial_pose.pose.pose.orientation.x = qx
        initial_pose.pose.pose.orientation.y = qy
        initial_pose.pose.pose.orientation.z = qz
        initial_pose.pose.pose.orientation.w = qw
        
        # Set covariance matrix (36 elements, all zeros as in your command)
        initial_pose.pose.covariance = [0.0] * 36
        
        # Publish multiple times to ensure AMCL receives it
        import time
        for i in range(5):
            # Update timestamp for each publish
            initial_pose.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_publisher.publish(initial_pose)
            
            # Small delay between publishes
            if i < 4:  # Don't delay after the last publish
                time.sleep(0.5)
        
        self.get_logger().info(f"Published initial pose (attempt {i+1}/5): x={x}, y={y}, z={z}, roll={roll}, pitch={pitch}, yaw={yaw}")
        self.get_logger().info("Initial pose sent to nav2/AMCL (5 times for reliability)")

    def _get_current_pose(self) -> dict:
        """
        Get current robot pose from odometry.
        Returns a dictionary with x, y, z, roll, pitch, yaw.
        Falls back to stored pose if no odometry available.
        """
        if self.latest_odom is not None:
            # Extract position
            x = self.latest_odom.pose.pose.position.x
            y = self.latest_odom.pose.pose.position.y
            z = self.latest_odom.pose.pose.position.z
            
            # Extract orientation and convert quaternion to euler
            orientation = self.latest_odom.pose.pose.orientation
            # Convert quaternion to euler angles
            # Note: This is a simplified conversion, you might want to use tf_transformations for more accuracy
            import math
            
            # Extract yaw from quaternion (simplified)
            siny_cosp = 2 * (orientation.w * orientation.z + orientation.x * orientation.y)
            cosy_cosp = 1 - 2 * (orientation.y * orientation.y + orientation.z * orientation.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            
            # For now, assuming roll and pitch are 0 (ground robot)
            roll = 0.0
            pitch = 0.0
            
            current_pose = {
                'x': x,
                'y': y, 
                'z': z,
                'roll': roll,
                'pitch': pitch,
                'yaw': yaw
            }
            
            self.get_logger().debug(f"Current pose from odometry: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
            return current_pose
        else:
            self.get_logger().warn("No odometry data available, using stored pose")
            return self.current_pose

    def _execute_tasks(self, root: TaskLeaf) -> bool:
        ret: bool = True
        curr: TaskLeaf = root
        while curr is not None:
            # TODO: decide if returning the entire action message result is a better design
            # TODO: feedback can be parsed by function from within tasking.py for each respective TaskLeaf subclass
            success: bool = self.action_callback_map[curr.action_type](curr)
            # if you have a conditional statment, this will always come first
            if curr.has_conditionals:
                for b, c in zip(curr.branches, curr.conditionals):
                    if isinstance(c.value, bool):
                        if c.value == success:
                            self.get_logger().info(
                                f"Executing {success} {c.comparator} {c.value} conditional branch of {curr.name}"
                            )
                            self._execute_tasks(b)
                    else:
                        self.get_logger().error(
                            f"Currently, {type(c.value)} comparisons are not supported. See {curr.name} and fix."
                        )
                        return False

            curr = curr.next

        return ret

    def _send_nav2_relative_goal(self, task: MoveToRelativeLocationLeaf) -> bool:
        """
        Send relative location goal to nav2 NavigateToPose action server.
        This converts relative coordinates to absolute coordinates and sends to nav2.
        """
        # Get current robot pose from odometry
        current_pose = self._get_current_pose()
        
        # Create NavigateToPose goal
        goal = NavigateToPose.Goal()
        
        # Create PoseStamped message
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"  # or "base_link" depending on your setup
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        
        # Calculate absolute position from current pose + relative offset
        goal.pose.pose.position.x = current_pose['x'] + task.x
        goal.pose.pose.position.y = current_pose['y'] + task.y
        goal.pose.pose.position.z = current_pose['z']  # Keep current Z
        
        # Convert euler angles to quaternion for orientation
        # Using the same quaternion conversion as in MoveToGPSLocationLeaf
        from .tasking import MoveToGPSLocationLeaf
        qx, qy, qz, qw = MoveToGPSLocationLeaf.quaternion_from_euler(
            task.roll, task.pitch, current_pose['yaw'] + task.yaw
        )
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.nav2_navigate_client.wait_for_server()
        self.get_logger().info(
            f"Nav2 NavigateToPose server available. Sending relative move task {task.name}..."
        )
        self.get_logger().info(
            f"Current position: x={current_pose['x']:.2f}, y={current_pose['y']:.2f}, yaw={current_pose['yaw']:.2f}"
        )
        self.get_logger().info(
            f"Moving relative: x={task.x}m, y={task.y}m, yaw={task.yaw}rad from current position"
        )
        self.get_logger().info(
            f"Target absolute position: x={goal.pose.pose.position.x:.2f}, y={goal.pose.pose.position.y:.2f}"
        )

        # core logic for synchronous action call with feedback
        future = self.nav2_navigate_client.send_goal_async(goal, feedback_callback=self._nav2_feedback_callback)
        rclpy.spin_until_future_complete(self, future)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 goal was rejected")
            return False
        
        self.get_logger().info("Nav2 goal accepted, waiting for result...")
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        result = self._result_callback(result_future)

        self.get_logger().debug(
            f"Nav2 NavigateToPose Result: \n\
        Target X = {goal.pose.pose.position.x} \n\
        Target Y = {goal.pose.pose.position.y} \n\
        Completed = {result is not None}"
        )

        # NavigateToPose doesn't have a 'success' field, so we check if we got a result
        return result is not None

    def _nav2_feedback_callback(self, feedback_msg):
        """Feedback callback for NavigateToPose action"""
        feedback = feedback_msg.feedback
        
        # NavigateToPose feedback contains current_pose and distance_remaining
        if hasattr(feedback, 'current_pose') and hasattr(feedback, 'distance_remaining'):
            current_pos = feedback.current_pose.pose.position
            distance_remaining = feedback.distance_remaining
            
            self.get_logger().info(
                f"Navigation feedback: Current position: x={current_pos.x:.2f}, y={current_pos.y:.2f}, "
                f"Distance remaining: {distance_remaining:.2f}m"
            )
        elif hasattr(feedback, 'distance_remaining'):
            # Some Nav2 versions might only have distance_remaining
            distance_remaining = feedback.distance_remaining
            self.get_logger().info(f"Navigation feedback: Distance remaining: {distance_remaining:.2f}m")
        else:
            # Fallback if feedback structure is different
            self.get_logger().info("Navigation feedback received")

    def _result_callback(self, future):
        """Action Result Callback"""
        try:
            result = future.result().result
            # We determine success based on getting a result without exception
            self.get_logger().info(f"Action completed successfully")
            return result
        except Exception as e:
            self.get_logger().error(f"Action failed: {e}")
            return None

    def _odom_callback(self, msg: Odometry):
        """Callback for odometry messages to track current robot pose"""
        self.latest_odom = msg
        
def main(args=None) -> None:
    mp: MissionInterface = None

    try:
        # Initialize ROS Client Libraries (RCL) for Python:
        rclpy.init(args=args)
        mp = MissionInterface()

        try:
            rclpy.spin(mp)
        except SystemExit:
            mp.get_logger().info("Graceful exit and receipt of MissionPlan...")

    except KeyboardInterrupt:
        sys.exit(0)
    finally:
        if mp is not None:
            mp.destroy_node()