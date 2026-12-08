"""Blocking access to MoveIt, the TIAGo controllers and the planning scene.

Every call waits for its result, so the owning node must be spun by a multi-threaded executor
and call these methods from a callback (e.g. an action server).
"""
import math
import threading

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.time import Time

from builtin_interfaces.msg import Duration as DurationMsg
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, MoveItErrorCodes,
                             PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint


def matrix_to_pose(matrix):
    """geometry_msgs/Pose of a 4 x 4 matrix."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in matrix[:3, 3])
    x, y, z, w = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (
        float(x), float(y), float(z), float(w))
    return pose


def transform_to_matrix(transform):
    t, q = transform.translation, transform.rotation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = (t.x, t.y, t.z)
    return matrix


class RobotInterface:

    def __init__(self, node, tf_buffer, group='arm_torso', tip_link='gripper_grasping_frame',
                 world_frame='map', velocity_scaling=0.5, arm_group='arm', torso_joint='torso_lift_joint'):
        self.node = node
        self.tf_buffer = tf_buffer
        self.group = group
        self.arm_group = arm_group          # the same group without the torso
        self.torso_joint = torso_joint
        self.tip_link = tip_link
        self.world_frame = world_frame
        self.velocity_scaling = velocity_scaling
        callbacks = ReentrantCallbackGroup()
        self.ik_client = node.create_client(GetPositionIK, '/compute_ik', callback_group=callbacks)
        self.cartesian_client = node.create_client(GetCartesianPath, '/compute_cartesian_path',
                                                   callback_group=callbacks)
        self.scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=callbacks)
        self.move_group = ActionClient(node, MoveGroup, '/move_action', callback_group=callbacks)
        self.executor = ActionClient(node, ExecuteTrajectory, '/execute_trajectory', callback_group=callbacks)
        self.gripper = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                                    callback_group=callbacks)
        self.head = ActionClient(node, FollowJointTrajectory, '/head_controller/follow_joint_trajectory',
                                 callback_group=callbacks)
        self.joints = {}
        node.create_subscription(JointState, '/joint_states', self._store_joints, 10, callback_group=callbacks)

    def _store_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    # ------------------------------------------------------------------------------------------
    # Waiting helpers
    # ------------------------------------------------------------------------------------------

    @staticmethod
    def _wait(future, timeout_s):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout_s):
            raise TimeoutError('no answer in time')
        return future.result()

    def _call(self, client, request, timeout_s=10.0):
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'service {client.srv_name} is not available')
        return self._wait(client.call_async(request), timeout_s)

    def _action(self, client, goal, timeout_s):
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'action {client._action_name} is not available')
        handle = self._wait(client.send_goal_async(goal), 10.0)
        if not handle.accepted:
            raise RuntimeError(f'action {client._action_name} rejected the goal')
        return self._wait(handle.get_result_async(), timeout_s).result

    def stamped(self, matrix, frame=None):
        msg = PoseStamped()
        msg.header.frame_id = frame or self.world_frame
        msg.pose = matrix_to_pose(matrix)
        return msg

    def lookup(self, target, source):
        """4 x 4 pose of frame `source` in frame `target` (latest available)."""
        transform = self.tf_buffer.lookup_transform(target, source, Time(), timeout=Duration(seconds=1.0))
        return transform_to_matrix(transform.transform)

    # ------------------------------------------------------------------------------------------
    # Kinematics and motion
    # ------------------------------------------------------------------------------------------

    def solve_ik(self, pose, avoid_collisions=True, timeout_s=0.1, attempts=3):
        """Joint positions {name: value} that put the tip link at a world pose, or None."""
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = self.group, self.tip_link
        ik.pose_stamped = self.stamped(pose)
        ik.robot_state.is_diff = True
        ik.avoid_collisions = avoid_collisions
        ik.timeout = DurationMsg(sec=int(timeout_s), nanosec=int((timeout_s % 1) * 1e9))
        for _ in range(attempts):
            response = self._call(self.ik_client, request)
            if response.error_code.val == MoveItErrorCodes.SUCCESS:
                state = response.solution.joint_state
                return dict(zip(state.name, state.position))
        return None

    def move_joints(self, positions, planning_time_s=5.0, attempts=3):
        """Plan and execute a collision-free motion to joint positions {name: value}.

        When the torso is already at its target, only the arm group is planned, so the torso
        stays where it is instead of wandering along a sampled path."""
        group = self.group
        torso = positions.get(self.torso_joint)
        if torso is not None and abs(self.joints.get(self.torso_joint, torso + 1.0) - torso) < 0.01:
            group = self.arm_group
            positions = {k: v for k, v in positions.items() if k != self.torso_joint}
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = group
        request.num_planning_attempts = attempts
        request.allowed_planning_time = planning_time_s
        request.max_velocity_scaling_factor = self.velocity_scaling
        request.max_acceleration_scaling_factor = self.velocity_scaling
        request.start_state.is_diff = True
        constraints = Constraints()
        for name, value in positions.items():
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(value), tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        result = self._action(self.move_group, goal, 90.0)
        return result.error_code.val == MoveItErrorCodes.SUCCESS

    def move_to_pose(self, pose):
        """Joint-space motion to a world pose of the tip link (inverse kinematics, then planning)."""
        positions = self.solve_ik(pose)
        if positions is None:
            return False
        return self.move_group_joints(positions)

    def move_group_joints(self, positions):
        """Joint-space motion to the arm and torso joints of joint positions {name: value}."""
        return self.move_joints({k: v for k, v in positions.items() if k.startswith(('arm_', 'torso_'))})

    def _cartesian_request(self, poses, avoid_collisions, start=None):
        """Straight-line path request through world poses, from the current state or from joint
        positions {name: value}."""
        request = GetCartesianPath.Request()
        request.header.frame_id = self.world_frame
        request.start_state.is_diff = True
        if start is not None:
            request.start_state.joint_state = JointState(name=list(start), position=[float(v) for v in start.values()])
        request.group_name, request.link_name = self.group, self.tip_link
        request.waypoints = [matrix_to_pose(p) for p in poses]
        request.max_step = 0.01
        request.jump_threshold = 0.0
        request.avoid_collisions = avoid_collisions
        return request

    def linear_fraction(self, start, poses):
        """Fraction of a straight-line path of the tip link through world poses that the arm can
        follow from joint positions {name: value} (nothing is executed)."""
        return self._call(self.cartesian_client, self._cartesian_request(poses, False, start)).fraction

    def move_linear(self, poses, avoid_collisions=False, min_fraction=0.95):
        """Straight-line motion of the tip link through world poses.

        The path is executed when at least min_fraction of it can be followed (min_fraction = 0
        executes whatever part is feasible, e.g. to get out of a bin)."""
        response = self._call(self.cartesian_client, self._cartesian_request(poses, avoid_collisions))
        if response.fraction < min_fraction or len(response.solution.joint_trajectory.points) < 2:
            return False
        trajectory = response.solution.joint_trajectory
        self._slow_down(trajectory, self.velocity_scaling * 0.5)
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = response.solution
        result = self._action(self.executor, goal, 60.0)
        return result.error_code.val == MoveItErrorCodes.SUCCESS

    @staticmethod
    def _slow_down(trajectory, factor):
        """Stretch the timing of a joint trajectory by 1 / factor."""
        if factor >= 1.0:
            return
        for point in trajectory.points:
            t = (point.time_from_start.sec + point.time_from_start.nanosec * 1e-9) / factor
            point.time_from_start = DurationMsg(sec=int(t), nanosec=int((t % 1) * 1e9))
            point.velocities = [v * factor for v in point.velocities]
            point.accelerations = [a * factor * factor for a in point.accelerations]

    # ------------------------------------------------------------------------------------------
    # Gripper and head
    # ------------------------------------------------------------------------------------------

    def set_gripper(self, finger_position, duration_s=1.5):
        """Move both fingers to a position (0 closed, 0.045 open) and return where they stopped."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_left_finger_joint', 'gripper_right_finger_joint']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[finger_position, finger_position],
            time_from_start=DurationMsg(sec=int(duration_s), nanosec=int((duration_s % 1) * 1e9)))]
        try:
            self._action(self.gripper, goal, duration_s + 5.0)
        except RuntimeError:
            pass         # a blocked finger aborts the trajectory; the positions tell what happened
        return self.gripper_opening()

    def gripper_opening(self):
        return self.joints.get('gripper_left_finger_joint', 0.0) + self.joints.get('gripper_right_finger_joint', 0.0)

    def look_at(self, point, base_frame='base_footprint', duration_s=1.5):
        """Turn the head towards a world point."""
        world_T_base = self.lookup(self.world_frame, base_frame)
        target = np.linalg.inv(world_T_base) @ np.append(point, 1.0)
        head = self.lookup(base_frame, 'head_2_link')[:3, 3]
        pan = math.atan2(target[1] - head[1], target[0] - head[0])
        distance = math.hypot(target[0] - head[0], target[1] - head[1])
        tilt = math.atan2(target[2] - head[2], distance)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['head_1_joint', 'head_2_joint']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(np.clip(pan, -1.24, 1.24)), float(np.clip(tilt, -0.98, 0.72))],
            time_from_start=DurationMsg(sec=int(duration_s), nanosec=int((duration_s % 1) * 1e9)))]
        self._action(self.head, goal, duration_s + 5.0)

    # ------------------------------------------------------------------------------------------
    # Planning scene
    # ------------------------------------------------------------------------------------------

    def add_boxes(self, object_id, boxes):
        """Add (or replace) a collision object made of boxes [(4 x 4 world pose, (sx, sy, sz))]."""
        obj = CollisionObject()
        obj.id = object_id
        obj.header.frame_id = self.world_frame
        obj.operation = CollisionObject.ADD
        for pose, size in boxes:
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(s) for s in size]))
            obj.primitive_poses.append(matrix_to_pose(pose))
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(obj)
        return self._call(self.scene_client, ApplyPlanningScene.Request(scene=scene)).success

    def attach_box(self, object_id, link, pose, size, touch_links):
        """Attach a box to a link of the robot (pose in the link frame), so that motions are planned
        with it; the links in touch_links may touch it."""
        attached = AttachedCollisionObject(link_name=link, touch_links=list(touch_links))
        attached.object.id = object_id
        attached.object.header.frame_id = link
        attached.object.operation = CollisionObject.ADD
        attached.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size]))
        attached.object.primitive_poses.append(matrix_to_pose(pose))
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)
        return self._call(self.scene_client, ApplyPlanningScene.Request(scene=scene)).success

    def detach_object(self, object_id):
        """Remove an attached object from the robot and from the planning scene."""
        attached = AttachedCollisionObject()
        attached.object.id = object_id
        attached.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(attached)
        scene.world.collision_objects.append(CollisionObject(id=object_id, operation=CollisionObject.REMOVE))
        return self._call(self.scene_client, ApplyPlanningScene.Request(scene=scene)).success

    def remove_objects(self, object_ids):
        """Remove collision objects from the planning scene."""
        scene = PlanningScene(is_diff=True)
        for object_id in object_ids:
            scene.world.collision_objects.append(CollisionObject(id=object_id, operation=CollisionObject.REMOVE))
        return self._call(self.scene_client, ApplyPlanningScene.Request(scene=scene)).success
