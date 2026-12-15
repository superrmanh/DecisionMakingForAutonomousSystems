#!/usr/bin/env python3
"""Starts the bin-picking behaviour tree after a delay (start_tree:=true in bin_picking.launch.py).

The client connects to the tree executor as soon as it is up, well before the goal is sent: the
response to a goal that is sent right after the connection can get lost, and the tree then does not
run. A goal without a response is sent again.

Action /behaviour_tree_server (btcpp_ros2_interfaces/ExecuteTree)
"""
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from btcpp_ros2_interfaces.action import ExecuteTree


class TreeStarter(Node):

    def __init__(self):
        super().__init__('start_tree')
        self.tree = self.declare_parameter('tree', 'BinPicking').value
        self.delay = self.declare_parameter('delay', 60.0).value                        # [s], wall time
        self.response_timeout = self.declare_parameter('response_timeout', 10.0).value  # [s]
        self.client = ActionClient(self, ExecuteTree, '/behaviour_tree_server')

    def run(self):
        start = time.monotonic()
        while not self.client.wait_for_server(timeout_sec=1.0):
            pass
        while time.monotonic() - start < self.delay:
            rclpy.spin_once(self, timeout_sec=0.5)
        while True:
            response = self.client.send_goal_async(ExecuteTree.Goal(target_tree=self.tree))
            rclpy.spin_until_future_complete(self, response, timeout_sec=self.response_timeout)
            if response.done():
                break
            self.get_logger().warning('No response to the goal, sending it again')
        if not response.result().accepted:
            self.get_logger().error(f'{self.tree} was rejected by the tree executor')
            return
        self.get_logger().info(f'{self.tree} started')
        result = response.result().get_result_async()
        rclpy.spin_until_future_complete(self, result)
        self.get_logger().info(result.result().result.return_message)


def main():
    rclpy.init()
    node = TreeStarter()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
