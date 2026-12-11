"""Grasp helper for Gazebo: keeps the part between the fingers attached to the wrist.

Gazebo Classic does not hold small objects reliably by friction alone, and the position-controlled
fingers push through a part instead of stopping on it. While a part is attached its pose is set
every cycle to follow the wrist, with the offset it had when it was attached. A part moved like
that does not yield to contacts and would push the robot around, so a copy without collisions
takes its place, and the part itself waits outside of the room until it is released. Only used in
simulation.

Service /bin_picking/sim_grasp (std_srvs/SetBool): true attaches the part model nearest to the
point held between the finger pads, false releases it (it then falls under gravity).
"""
import os
import xml.etree.ElementTree as ElementTree

import numpy as np

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import SetEntityState, SpawnEntity
from scipy.spatial.transform import Rotation
from std_srvs.srv import SetBool

HELD_COPY = 'held_part_copy'       # model of the simulator shown while a part is held
STORAGE = ((50.0, 50.0, 0.1), (52.0, 50.0, 0.1))   # places out of the way of a held part and of its copy [m]


def to_matrix(pose):
    matrix = np.eye(4)
    q = pose.orientation
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = (pose.position.x, pose.position.y, pose.position.z)
    return matrix


class SimGrasp(Node):

    def __init__(self):
        super().__init__('sim_grasp')
        self.model_prefix = self.declare_parameter('model_prefix', 'alucast_part').value
        self.wrist_link = self.declare_parameter('wrist_link', 'tiago::wrist_ft_link').value
        # Point between the finger pads in the wrist link frame (the fingers point along its z axis).
        # The fingers hold a part off its centre, so its centre may lie a few centimetres away.
        self.grasp_point = np.array(self.declare_parameter('grasp_point', [0.0, 0.0, 0.23]).value + [1.0])
        self.max_distance = self.declare_parameter('max_distance', 0.05).value
        self.links, self.models = {}, {}
        self.model_names = set()          # names of the models of the simulator
        self.attached = None         # (model name, wrist_T_part)
        group = ReentrantCallbackGroup()
        self.create_subscription(LinkStates, '/gazebo/link_states', self.store_links, 10, callback_group=group)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.store_models, 10, callback_group=group)
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state', callback_group=group)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity', callback_group=group)
        self.copy_requested = False
        self.create_service(SetBool, '/bin_picking/sim_grasp', self.toggle, callback_group=group)
        self.create_timer(1.0 / self.declare_parameter('rate', 50.0).value, self.follow, callback_group=group)

    def store_links(self, msg):
        self.links = {name: pose for name, pose in zip(msg.name, msg.pose) if name == self.wrist_link}

    def store_models(self, msg):
        self.model_names = set(msg.name)
        self.models = {name: pose for name, pose in zip(msg.name, msg.pose) if name.startswith(self.model_prefix)}

    def toggle(self, request, response):
        if not request.data:
            released, self.attached = self.attached, None
            if released:
                self.move(HELD_COPY, self.held_pose(released[1]), STORAGE[1])
                self.move(released[0], self.held_pose(released[1]))
            response.success, response.message = True, f'released {released[0] if released else "nothing"}'
            return response
        if self.wrist_link not in self.links:
            response.success, response.message = False, 'no gripper state from Gazebo'
            return response
        wrist = to_matrix(self.links[self.wrist_link])
        centre = (wrist @ self.grasp_point)[:3]
        distances = {name: np.linalg.norm(to_matrix(pose)[:3, 3] - centre) for name, pose in self.models.items()}
        if not distances or min(distances.values()) > self.max_distance:
            response.success, response.message = False, 'no part between the fingers'
            return response
        name = min(distances, key=distances.get)
        if HELD_COPY not in self.model_names:
            response.success, response.message = False, 'the copy of the part is not in the simulator yet'
            return response
        part_pose = to_matrix(self.models[name])
        self.move(name, part_pose, STORAGE[0])
        self.attached = (name, np.linalg.inv(wrist) @ part_pose)
        response.success, response.message = True, f'attached {name}'
        self.get_logger().info(response.message)
        return response

    def spawn_copy(self):
        """Add the copy of a part to the simulator, once it is running."""
        self.copy_requested = True
        path = os.path.join(get_package_share_directory('tiago_bin_picking'), 'models', 'alucast_part', 'model.sdf')
        part = ElementTree.parse(path).getroot()
        for link in part.iter('link'):
            for collision in link.findall('collision'):
                link.remove(collision)
            ElementTree.SubElement(link, 'gravity').text = '0'
        request = SpawnEntity.Request(name=HELD_COPY, xml=ElementTree.tostring(part, encoding='unicode'))
        position = request.initial_pose.position
        position.x, position.y, position.z = STORAGE[1]
        self.spawn_client.call_async(request)

    def held_pose(self, wrist_T_part):
        return to_matrix(self.links[self.wrist_link]) @ wrist_T_part

    def move(self, name, pose, position=None):
        """Set the pose of a model of the simulator, optionally at another position."""
        request = SetEntityState.Request()
        state = request.state
        state.name, state.reference_frame = name, 'world'
        x, y, z = pose[:3, 3] if position is None else position
        state.pose.position.x, state.pose.position.y, state.pose.position.z = float(x), float(y), float(z)
        x, y, z, w = Rotation.from_matrix(pose[:3, :3]).as_quat()
        state.pose.orientation.x, state.pose.orientation.y = float(x), float(y)
        state.pose.orientation.z, state.pose.orientation.w = float(z), float(w)
        self.set_state.call_async(request)

    def follow(self):
        if not self.copy_requested and self.spawn_client.service_is_ready() and self.models:
            self.spawn_copy()
        attached = self.attached
        if attached is not None and self.wrist_link in self.links:
            self.move(HELD_COPY, self.held_pose(attached[1]))


def main(args=None):
    rclpy.init(args=args)
    node = SimGrasp()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
