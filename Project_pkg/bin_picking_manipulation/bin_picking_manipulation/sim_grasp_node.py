"""Grasp helper for Gazebo: keeps the part between the fingers attached to the wrist.

Gazebo Classic does not hold small objects reliably by friction alone, and the position-controlled
fingers push through a part instead of stopping on it. While a part is attached its pose is set
every cycle to follow the wrist, with the offset it had when it was attached. Only used in
simulation.

Service /bin_picking/sim_grasp (std_srvs/SetBool): true attaches the part model nearest to the
point held between the finger pads, false releases it (it then falls under gravity).
"""
import numpy as np

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from gazebo_msgs.msg import LinkStates, ModelStates
from gazebo_msgs.srv import SetEntityState
from scipy.spatial.transform import Rotation
from std_srvs.srv import SetBool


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
        self.max_distance = self.declare_parameter('max_distance', 0.08).value
        self.links, self.models = {}, {}
        self.attached = None         # (model name, wrist_T_part)
        group = ReentrantCallbackGroup()
        self.create_subscription(LinkStates, '/gazebo/link_states', self.store_links, 10, callback_group=group)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.store_models, 10, callback_group=group)
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state', callback_group=group)
        self.create_service(SetBool, '/bin_picking/sim_grasp', self.toggle, callback_group=group)
        self.create_timer(1.0 / self.declare_parameter('rate', 50.0).value, self.follow, callback_group=group)

    def store_links(self, msg):
        self.links = {name: pose for name, pose in zip(msg.name, msg.pose) if name == self.wrist_link}

    def store_models(self, msg):
        self.models = {name: pose for name, pose in zip(msg.name, msg.pose) if name.startswith(self.model_prefix)}

    def toggle(self, request, response):
        if not request.data:
            released = self.attached[0] if self.attached else 'nothing'
            self.attached = None
            response.success, response.message = True, f'released {released}'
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
        self.attached = (name, np.linalg.inv(wrist) @ to_matrix(self.models[name]))
        response.success, response.message = True, f'attached {name}'
        self.get_logger().info(response.message)
        return response

    def follow(self):
        if self.attached is None or self.wrist_link not in self.links:
            return
        name, wrist_T_part = self.attached
        pose = to_matrix(self.links[self.wrist_link]) @ wrist_T_part
        request = SetEntityState.Request()
        state = request.state
        state.name, state.reference_frame = name, 'world'
        state.pose.position.x, state.pose.position.y, state.pose.position.z = (float(v) for v in pose[:3, 3])
        x, y, z, w = Rotation.from_matrix(pose[:3, :3]).as_quat()
        state.pose.orientation.x, state.pose.orientation.y = float(x), float(y)
        state.pose.orientation.z, state.pose.orientation.w = float(z), float(w)
        self.set_state.call_async(request)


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
