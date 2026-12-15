"""Grasp helper for Gazebo: keeps the part between the fingers attached to the wrist.

Gazebo Classic does not hold small objects reliably by friction alone, and the position-controlled
fingers push through a part instead of stopping on it. While a part is attached its pose is set
every cycle to follow the wrist, with the offset it had when it was attached. A part moved like
that does not yield to contacts and would push the robot around, so a copy without collisions
takes its place, and the part itself waits outside of the room until it is released. Only used in
simulation.

Service /bin_picking/sim_grasp (bin_picking_interfaces/SimGrasp): attaches the part model with the
largest share of its surface between the finger pads, if that share is large enough and the part is
about as wide there as the grasp was planned for, and returns that width, to which the fingers then
close. They centre the part as they close on it. A release lets the part fall under gravity.

Topic /bin_picking/sim_grasp_attempt (std_msgs/String, JSON): the poses of the wrist and of the parts
in every attempt, with the share of each part between the fingers and its width there.
"""
import json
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
from std_msgs.msg import String

from bin_picking_interfaces.srv import SimGrasp as SimGraspService
from bin_picking_perception.template import load_template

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
        self.finger_links = self.declare_parameter('finger_links', [
            'tiago::gripper_left_finger_link', 'tiago::gripper_right_finger_link']).value
        # Finger pads in the wrist link frame [m]: they point along z, close along x and are pad_width
        # wide along y.
        self.pad_start = self.declare_parameter('pad_start', 0.135).value
        self.pad_tip = self.declare_parameter('pad_tip', 0.240).value
        self.pad_width = self.declare_parameter('pad_width', 0.050).value
        self.min_share = self.declare_parameter('min_share', 0.20).value      # of the part surface
        # Largest difference between the planned and the measured width of the part [m]
        self.width_tolerance = self.declare_parameter('width_tolerance', 0.015).value
        template = self.declare_parameter('template_file', os.path.join(
            get_package_share_directory('bin_picking_perception'), 'models', 'alucast_part.ply')).value
        points = load_template(template, 'AluminumCastPart').subsample(0.004)[0]
        self.part_points = np.column_stack([points, np.ones(len(points))])
        self.links, self.models = {}, {}
        self.model_names = set()          # names of the models of the simulator
        self.attached = None         # (model name, wrist_T_part, its extent between the pads along x)
        group = ReentrantCallbackGroup()
        self.create_subscription(LinkStates, '/gazebo/link_states', self.store_links, 10, callback_group=group)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.store_models, 10, callback_group=group)
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state', callback_group=group)
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity', callback_group=group)
        self.copy_requested = False
        self.attempt_pub = self.create_publisher(String, '/bin_picking/sim_grasp_attempt', 10)
        self.create_service(SimGraspService, '/bin_picking/sim_grasp', self.toggle, callback_group=group)
        self.create_timer(1.0 / self.declare_parameter('rate', 50.0).value, self.follow, callback_group=group)

    def store_links(self, msg):
        wanted = {self.wrist_link, *self.finger_links}
        self.links = {name: pose for name, pose in zip(msg.name, msg.pose) if name in wanted}

    def store_models(self, msg):
        self.model_names = set(msg.name)
        self.models = {name: pose for name, pose in zip(msg.name, msg.pose) if name.startswith(self.model_prefix)}

    def toggle(self, request, response):
        if not request.attach:
            released, self.attached = self.attached, None
            if released:
                self.move(HELD_COPY, self.held_pose(released[1]), STORAGE[1])
                self.move(released[0], self.held_pose(released[1]))
            response.success, response.message = True, f'released {released[0] if released else "nothing"}'
            return response
        if not {self.wrist_link, *self.finger_links} <= set(self.links):
            response.success, response.message = False, 'no gripper state from Gazebo'
            return response
        wrist = to_matrix(self.links[self.wrist_link])
        grips = {name: self.between_fingers(wrist, to_matrix(pose)) for name, pose in self.models.items()}
        name = max(grips, key=lambda n: grips[n][0], default=None)
        share, low, high = grips.get(name, (0.0, 0.0, 0.0))
        response.width = high - low
        found = (f'{100 * share:.0f} % of {name} between the fingers, {1000 * response.width:.0f} mm wide, '
                 f'{1000 * request.expected_width:.0f} mm planned')
        held = share >= self.min_share and abs(response.width - request.expected_width) <= self.width_tolerance
        self.report_attempt(wrist, grips, request.expected_width, name if held else None)
        if not held:
            response.success, response.message = False, f'no grasp: {found}'
            self.get_logger().info(response.message)
            return response
        if HELD_COPY not in self.model_names:
            response.success, response.message = False, 'the copy of the part is not in the simulator yet'
            return response
        part_pose = to_matrix(self.models[name])
        self.move(name, part_pose, STORAGE[0])
        self.attached = (name, np.linalg.inv(wrist) @ part_pose, (low, high))
        response.success, response.message = True, f'attached: {found}'
        self.get_logger().info(response.message)
        return response

    def finger_positions(self, wrist):
        """Positions of the two finger pads along the closing axis (x) of the wrist link."""
        to_wrist = np.linalg.inv(wrist)
        return sorted(float((to_wrist @ to_matrix(self.links[link]))[0, 3]) for link in self.finger_links)

    def between_fingers(self, wrist, part):
        """Share of the surface points of a part that lie between the finger pads, and the lowest and
        highest of them along the closing axis."""
        first, second = self.finger_positions(wrist)
        x, y, z = (np.linalg.inv(wrist) @ part @ self.part_points.T)[:3]
        between = ((x > first) & (x < second) & (np.abs(y) < self.pad_width / 2) &
                   (z > self.pad_start) & (z < self.pad_tip))
        if not between.any():
            return 0.0, 0.0, 0.0
        return float(between.mean()), float(x[between].min()), float(x[between].max())

    def report_attempt(self, wrist, grips, expected_width, attached):
        self.attempt_pub.publish(String(data=json.dumps({
            'attached': attached, 'expected_width': expected_width, 'wrist': wrist.tolist(),
            'shares': {name: grip[0] for name, grip in grips.items()},
            'widths': {name: grip[2] - grip[1] for name, grip in grips.items()},
            'fingers': {link: to_matrix(self.links[link]).tolist() for link in self.finger_links},
            'parts': {name: to_matrix(self.models[name]).tolist() for name in grips}})))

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
            name, wrist_T_part, (low, high) = attached
            # A finger that reaches the part pushes it along, towards the other finger.
            first, second = self.finger_positions(to_matrix(self.links[self.wrist_link]))
            if high - low >= second - first:
                shift = (first + second - low - high) / 2
            else:
                shift = max(first - low, 0.0) + min(second - high, 0.0)
            if shift:
                wrist_T_part = wrist_T_part.copy()
                wrist_T_part[0, 3] += shift
                if self.attached is attached:
                    self.attached = (name, wrist_T_part, (low + shift, high + shift))
            self.move(HELD_COPY, self.held_pose(wrist_T_part))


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
