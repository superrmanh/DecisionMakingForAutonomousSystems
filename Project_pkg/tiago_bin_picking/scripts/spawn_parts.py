#!/usr/bin/env python3
"""Fills a bin with parts at random poses when the simulation starts.

The parts are dropped into the bin one after another, each at a random position, heading and tilt,
so they end up spread over the floor, against the walls or on top of each other. A part that lands
outside the bin is dropped again.

Parameters: part_count (number of parts), seed (negative: different poses in every run), bin_name.
"""
import math
import os
import random

import rclpy
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.parameter import Parameter

PART_MODEL = 'alucast_part'
FLOOR_HALF = (0.1675, 0.125)     # half of the inner floor of the medium bin [m]
BIN_HEIGHT = 0.20                # [m]
WALL_MARGIN = 0.055              # distance from the walls to the centre of a dropped part [m]
DROP_HEIGHT = 0.19               # centre of a dropped part above the bottom of the bin [m]
MAX_TILT = math.radians(40.0)    # largest roll and pitch of a dropped part
SETTLE_TIME = 1.0                # simulated time for a part to come to rest [s]
MAX_DROPS = 5                    # attempts to get a part to stay in the bin


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def set_orientation(pose, roll, pitch, yaw):
    """Orientation of a pose from roll, pitch and yaw angles [rad]."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    pose.orientation.w = cr * cp * cy + sr * sp * sy
    pose.orientation.x = sr * cp * cy - cr * sp * sy
    pose.orientation.y = cr * sp * cy + sr * cp * sy
    pose.orientation.z = cr * cp * sy - sr * sp * cy


class PartSpawner(Node):

    def __init__(self):
        super().__init__('part_spawner', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.part_count = self.declare_parameter('part_count', 7).value
        seed = self.declare_parameter('seed', -1).value
        self.bin_name = self.declare_parameter('bin_name', 'blue_bin_medium').value
        self.random = random.Random(seed if seed >= 0 else None)
        self.models = {}         # model name -> pose in the simulator
        self.create_subscription(ModelStates, '/gazebo/model_states', self.store_models, 10)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        self.state_client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        model_file = os.path.join(get_package_share_directory('tiago_bin_picking'), 'models', PART_MODEL, 'model.sdf')
        with open(model_file) as stream:
            self.part_sdf = stream.read()

    def store_models(self, msg):
        self.models = dict(zip(msg.name, msg.pose))

    def wait_for_bin(self):
        """Waits until the simulator is running with the bin in the scene."""
        self.spawn_client.wait_for_service()
        self.state_client.wait_for_service()
        while rclpy.ok() and self.bin_name not in self.models:
            rclpy.spin_once(self, timeout_sec=0.5)

    def wait(self, seconds):
        """Waits for a simulated time while the subscriptions are served."""
        end = self.get_clock().now().nanoseconds + int(seconds * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        return future.result().success

    def random_pose(self):
        """Random pose above the floor of the bin, in the world frame."""
        bin_pose = self.models[self.bin_name]
        x, y = (self.random.uniform(-(half - WALL_MARGIN), half - WALL_MARGIN) for half in FLOOR_HALF)
        yaw = yaw_of(bin_pose.orientation)
        pose = Pose()
        pose.position.x = bin_pose.position.x + math.cos(yaw) * x - math.sin(yaw) * y
        pose.position.y = bin_pose.position.y + math.sin(yaw) * x + math.cos(yaw) * y
        pose.position.z = bin_pose.position.z + DROP_HEIGHT
        set_orientation(pose, self.random.uniform(-MAX_TILT, MAX_TILT), self.random.uniform(-MAX_TILT, MAX_TILT),
                        self.random.uniform(-math.pi, math.pi))
        return pose

    def in_bin(self, name):
        """Whether the centre of a part lies between the walls of the bin."""
        if name not in self.models:
            return False
        bin_pose, part = self.models[self.bin_name], self.models[name]
        yaw = yaw_of(bin_pose.orientation)
        dx, dy = part.position.x - bin_pose.position.x, part.position.y - bin_pose.position.y
        x, y = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
        return (abs(x) < FLOOR_HALF[0] and abs(y) < FLOOR_HALF[1] and
                0.0 < part.position.z - bin_pose.position.z < BIN_HEIGHT)

    def drop(self, name):
        """Drops a part into the bin, creating it the first time; returns whether it stayed inside."""
        for _ in range(MAX_DROPS):
            if name in self.models:
                request = SetEntityState.Request()
                request.state.name, request.state.reference_frame = name, 'world'
                request.state.pose = self.random_pose()
                self.call(self.state_client, request)
            else:
                self.call(self.spawn_client, SpawnEntity.Request(name=name, xml=self.part_sdf,
                                                                 initial_pose=self.random_pose()))
            self.wait(SETTLE_TIME)
            if self.in_bin(name):
                return True
        return False

    def fill_bin(self):
        self.wait_for_bin()
        names = [f'{PART_MODEL}_{i + 1}' for i in range(self.part_count)]
        inside = sum(self.drop(name) for name in names)
        self.get_logger().info(f'{inside} of {len(names)} parts dropped into {self.bin_name}')


def main():
    rclpy.init()
    node = PartSpawner()
    try:
        node.fill_bin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
