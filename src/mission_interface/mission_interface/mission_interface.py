import os
import sys

import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory

from spot_interfaces.action import MoveToLocation

from .network_interface import NetworkInterface
from .mission_decoder import MissionDecoder
from .behavior_tree import BehaviorTree
from .tasking import (
    TaskLeaf,
    MoveToLocationLeaf,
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

        self.spot_move_to_location_client: ActionClient = ActionClient(
            self, MoveToLocation, "/spot_control/move_to_location_action"
        )

        self.action_callback_map: dict = {
            "moveToLocation": self._send_spot_go_to_goal,
        }

        # while True:
        self.nic.init_socket()
        ret: bool = self.run()
        self.nic.close_socket()
        #     if ret is True:
        #         break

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

    def _execute_tasks(self, root: TaskLeaf) -> None:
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

            curr = curr.next

    def _send_spot_go_to_goal(self, task: MoveToLocationLeaf) -> bool:
        goal: MoveToLocation.Goal = MoveToLocation.Goal()
        goal.task_name = task.name
        goal.lat = task.lat
        goal.lon = task.lon
        goal.quaternion = task.quaternion

        self.spot_move_to_location_client.wait_for_server()
        self.get_logger().info(
            f"Spot Move To Location server available. Sending move task {goal.task_name}..."
        )

        # core logic for synchronous action call
        future = self.spot_move_to_location_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        result_future = self._goal_response_callback(future)
        rclpy.spin_until_future_complete(self, result_future)
        result: MoveToLocation.Result = self._result_callback(result_future)

        self.get_logger().debug(
            f"Move To Result: \n\
        Latitude = {goal.lat} \n\
        Longitude = {goal.lon} \n\
        orientation = {goal.orientation.x}, {goal.orientation.y}, {goal.orientation.z}, {goal.orientation.w}\n\
        Success = {result.success}"
        )

        return result.success

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info("Goal rejected")
            return

        self.get_logger().info("Goal accepted")

        return goal_handle.get_result_async()

    def _result_callback(self, future):
        """Generic Action Result callback"""
        result = future.result().result
        self.get_logger().info(f"Result: Success = {result.success}")

        return result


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