"""Manipulation skills of the bin-picking task, on top of MoveIt and the TIAGo controllers.

Actions
  /bin_picking/move_arm (MoveArm): named arm and torso configuration, optionally turning the
      head to a TF frame (the observe pose used before inspecting a bin).
  /bin_picking/pick_part (PickPart): top-down grasp of a detected part (grasp_planner), straight
      approach and lift, then the reach pose above the table.
  /bin_picking/place_part (PlacePart): looks into the goal bin, asks the perception for the
      emptiest floor region, releases the part above it and goes back to the reach pose.
The arm is unfolded to the reach pose and folded home by the behaviour tree while the base stands
back from the table, so the pick and the place start and end there.
Every pick attempt is published on /bin_picking/grasp_outcome and its consequences are written
to the knowledge base (reachable, hasFreeGrasp, freeGraspRatio, graspFailed, picked, placedIn).
"""
import os
import threading
import time

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
import tf2_ros

from bin_picking_interfaces.action import MoveArm, PickPart, PlacePart
from bin_picking_interfaces.msg import GraspOutcome, PartArray
from bin_picking_interfaces.srv import FindDropPoint, SimGrasp
from bin_picking_perception.template import load_template
from bin_picking_reasoning.knowledge_base import Fact, KnowledgeBase
from bin_picking_reasoning.predicates import BinGeometry

from .grasp_planner import GraspParams, GripperModel, drop_poses, grasp_candidates, leaned, lift_paths, lifted
from .robot_interface import RobotInterface, transform_to_matrix


# Collision object of the held part and the gripper links allowed to touch it
HELD_PART = 'held_part'
GRIPPER_LINKS = ('gripper_link', 'gripper_left_finger_link', 'gripper_right_finger_link',
                 'gripper_grasping_frame', 'gripper_tool_link', 'wrist_ft_link', 'wrist_ft_tool_link', 'arm_7_link')

# Times a motion to a named pose is planned before the arm is lifted without collision checks
NAMED_POSE_ATTEMPTS = 4


def pose_to_matrix(pose):
    matrix = np.eye(4)
    q = pose.orientation
    matrix[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    matrix[:3, 3] = (pose.position.x, pose.position.y, pose.position.z)
    return matrix


def ratio_level(ratio):
    """Symbolic level of the share of collision-free grasp candidates."""
    return 'low' if ratio < 0.25 else 'mid' if ratio < 0.6 else 'high'


class Manipulation(Node):

    def __init__(self):
        super().__init__('manipulation')
        share = get_package_share_directory('bin_picking_manipulation')
        config_file = self.declare_parameter('config_file', os.path.join(share, 'config', 'manipulation.yaml')).value
        bins_file = self.declare_parameter('bins_file', os.path.join(
            get_package_share_directory('bin_picking_perception'), 'config', 'perception.yaml')).value
        template_file = self.declare_parameter('template_file', os.path.join(
            get_package_share_directory('bin_picking_perception'), 'models', 'alucast_part.ply')).value
        self.world_frame = self.declare_parameter('world_frame', 'map').value
        self.sim_grasp_service = self.declare_parameter('sim_grasp_service', '/bin_picking/sim_grasp').value

        with open(config_file) as stream:
            config = yaml.safe_load(stream)
        with open(bins_file) as stream:
            self.bins = yaml.safe_load(stream)['bins']
        self.named_poses = config['named_poses']
        self.holding_poses = config.get('holding_poses', {})
        self.gripper_model = GripperModel(**config.get('gripper', {}))
        self.grasp_params = GraspParams(**config.get('grasp', {}))
        self.max_candidates = int(config.get('max_candidates', 8))
        self.max_planned = int(config.get('max_planned', 3))
        self.part_half_height = float(config.get('part_half_height', 0.018))
        self.bin_wall = config.get('bin_wall', {'thickness': 0.012, 'height': 0.2})
        self.bin_tables = config.get('bin_tables', {})
        self.table_padding = float(config.get('table_padding', 0.02))
        self.part_points = load_template(template_file, 'AluminumCastPart').subsample(0.003)[0]
        # Bounding box of the part in its own frame, attached to the gripper while the part is held
        low, high = self.part_points.min(axis=0), self.part_points.max(axis=0)
        self.part_box_centre, self.part_box_size = (low + high) / 2, high - low + 0.01

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.robot = RobotInterface(self, self.tf_buffer, world_frame=self.world_frame,
                                    velocity_scaling=float(config.get('velocity_scaling', 0.5)))
        self.kb = KnowledgeBase(self)
        callbacks = ReentrantCallbackGroup()
        self.drop_client = self.create_client(FindDropPoint, '/bin_picking/find_drop_point', callback_group=callbacks)
        self.sim_grasp = (self.create_client(SimGrasp, self.sim_grasp_service, callback_group=callbacks)
                          if self.sim_grasp_service else None)
        self.parts = {}              # bin name -> last PartArray
        self.create_subscription(PartArray, '/bin_picking/parts', self.store_parts, 10, callback_group=callbacks)
        self.outcome_pub = self.create_publisher(GraspOutcome, '/bin_picking/grasp_outcome', 10)
        self.holding = None
        self.busy = threading.Lock()

        ActionServer(self, MoveArm, '/bin_picking/move_arm', self.move_arm, callback_group=callbacks)
        ActionServer(self, PickPart, '/bin_picking/pick_part', self.pick_part, callback_group=callbacks)
        ActionServer(self, PlacePart, '/bin_picking/place_part', self.place_part, callback_group=callbacks)
        self.get_logger().info('Manipulation ready')

    def store_parts(self, msg):
        self.parts[msg.bin_name] = msg

    @staticmethod
    def feedback(handle, action, text):
        msg = action.Feedback()
        msg.state = text
        handle.publish_feedback(msg)

    # ------------------------------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------------------------------

    def go_named(self, name):
        """Motion to a named configuration, or to its holding_poses counterpart while a part is held.
        The planner is randomised, so a failed motion is planned again (NAMED_POSE_ATTEMPTS) before the
        arm is moved without collision checks: an arm left inside a bin (its start state collides with
        the walls) is then lifted out; if planning still fails, the bins are taken out of the planning
        scene (they are added again before the next arm motion, pick or place)."""
        if name not in self.named_poses:
            raise ValueError(f'unknown pose {name}')
        if self.holding:
            name = self.holding_poses.get(name, name)
        target = self.named_poses[name]
        if any(self.robot.move_joints(target) for _ in range(NAMED_POSE_ATTEMPTS)):
            return True
        self.lift_out()
        if self.robot.move_joints(target):
            return True
        self.robot.remove_objects(list(self.bins))
        return self.robot.move_joints(target)

    def bin_geometry(self, bin_name):
        """BinGeometry of a bin from its TF frame and its sizes in the bin configuration."""
        spec = self.bins[bin_name]
        transform = self.tf_buffer.lookup_transform(self.world_frame, bin_name, rclpy.time.Time(),
                                                    timeout=rclpy.duration.Duration(seconds=1.0))
        floor = transform_to_matrix(transform.transform)
        floor[:3, 3] += floor[:3, 2] * spec['floor_offset']
        return BinGeometry(bin_name, floor, tuple(np.asarray(spec['floor_size']) / 2),
                           tuple(np.asarray(spec['rim_size']) / 2), float(spec['height']))

    def add_bin_to_scene(self, geometry):
        """Walls of a bin and the table below it (bin_tables) as collision objects."""
        t, h = self.bin_wall['thickness'], self.bin_wall['height']
        rx, ry = geometry.rim_half
        floor = geometry.pose
        boxes = []
        for sx, sy, ox, oy in ((t, 2 * ry + 2 * t, rx + t / 2, 0.0), (t, 2 * ry + 2 * t, -rx - t / 2, 0.0),
                               (2 * rx, t, 0.0, ry + t / 2), (2 * rx, t, 0.0, -ry - t / 2)):
            pose = floor.copy()
            pose[:3, 3] = floor[:3, :3] @ np.array([ox, oy, h / 2 - 0.005]) + floor[:3, 3]
            boxes.append((pose, (sx, sy, h)))

        table = self.bin_tables.get(geometry.name)
        if table is not None:
            # The table top is given in the bin frame, which lies floor_offset below the floor frame. The
            # table is a solid block down to the ground, so no arm motion passes below the edge of its top.
            sx, sy = table['size']
            cx, cy = table['centre']
            top = floor[:3, :3] @ np.array([cx, cy, -self.bins[geometry.name]['floor_offset']]) + floor[:3, 3]
            pose = floor.copy()
            pose[:3, 3] = (top[0], top[1], top[2] / 2)
            pad = 2 * self.table_padding
            boxes.append((pose, (sx + pad, sy + pad, top[2])))
        self.robot.add_boxes(geometry.name, boxes)

    def add_known_bins(self):
        """Adds to the planning scene every bin (and its table) whose frame has been published."""
        for name in self.bins:
            try:
                self.add_bin_to_scene(self.bin_geometry(name))
            except tf2_ros.TransformException:
                pass

    def simulated(self):
        """Whether the Gazebo grasp helper is running."""
        return self.sim_grasp is not None and self.sim_grasp.wait_for_service(timeout_sec=1.0)

    def set_sim_grasp(self, attach, expected_width=0.0):
        """Attach or release the part between the fingers in the simulator (no-op on a real robot).
        Returns the width of the attached part between the fingers, or None when there is none."""
        if not self.simulated():
            return None
        done = threading.Event()
        future = self.sim_grasp.call_async(SimGrasp.Request(attach=attach, expected_width=expected_width))
        future.add_done_callback(lambda _: done.set())
        if done.wait(25.0) and future.result().success and attach:
            return future.result().width
        return None

    def write_facts(self, facts):
        try:
            for fact in facts:
                self.kb.set_value(fact)
        except Exception as error:
            self.get_logger().warn(f'knowledge base not updated: {error}')

    def failures(self, part):
        try:
            values = [f.value for f in self.kb.facts('graspFailed') if f.object == part]
            return max((int(float(v)) for v in values), default=0)
        except Exception:
            return 0

    # ------------------------------------------------------------------------------------------
    # MoveArm
    # ------------------------------------------------------------------------------------------

    def move_arm(self, handle):
        goal = handle.request
        result = MoveArm.Result()
        try:
            self.add_known_bins()
            self.feedback(handle, MoveArm, f'moving to {goal.pose_name}')
            ok = self.go_named(goal.pose_name)
            if ok and goal.look_at:
                self.feedback(handle, MoveArm, f'looking at {goal.look_at}')
                target = self.robot.lookup(self.world_frame, goal.look_at)
                point = target[:3, 3] + target[:3, 2] * 0.05
                self.robot.look_at(point)
            result.success = ok
            result.message = f'at {goal.pose_name}' if ok else f'no motion to {goal.pose_name}'
        except Exception as error:
            result.success, result.message = False, str(error)
        (handle.succeed if result.success else handle.abort)()
        self.get_logger().info(f'move_arm {goal.pose_name}: {result.message}')
        return result

    # ------------------------------------------------------------------------------------------
    # PickPart
    # ------------------------------------------------------------------------------------------

    def pick_part(self, handle):
        goal = handle.request
        result = PickPart.Result()
        outcome = GraspOutcome(part_name=goal.part_name, bin_name=goal.bin_name)
        try:
            with self.busy:
                result.success, result.message = self.pick(handle, goal, outcome)
        except Exception as error:
            result.success, result.message = False, f'pick failed: {error}'
            outcome.failure_reason = outcome.failure_reason or 'error'
        outcome.success = result.success
        outcome.header.stamp = self.get_clock().now().to_msg()
        self.outcome_pub.publish(outcome)
        part = goal.part_name
        if result.success:
            self.write_facts([Fact.unary('picked', part)])
        else:
            self.write_facts([Fact.unary('graspFailed', part, self.failures(part) + 1)])
        (handle.succeed if result.success else handle.abort)()
        self.get_logger().info(f'pick {part}: {result.message}')
        return result

    def pick(self, handle, goal, outcome):
        parts = self.parts.get(goal.bin_name)
        target = next((p for p in parts.parts if p.name == goal.part_name), None) if parts else None
        if target is None:
            outcome.failure_reason = 'unknown_part'
            return False, f'{goal.part_name} was not seen in {goal.bin_name}'
        geometry = self.bin_geometry(goal.bin_name)
        self.add_bin_to_scene(geometry)
        # The parts were measured with respect to the bin. Its frame is published again after every dock,
        # so the parts follow it even when the odometry drifted since the inspection.
        shift = geometry.pose @ np.linalg.inv(pose_to_matrix(parts.bin_pose))
        part_pose = shift @ pose_to_matrix(target.pose)
        others = [shift @ pose_to_matrix(p.pose) for p in parts.parts if p.name != goal.part_name]
        obstacles = (np.vstack([self.part_points @ T[:3, :3].T + T[:3, 3] for T in others])
                     if others else np.zeros((0, 3)))

        self.feedback(handle, PickPart, 'planning grasps')
        candidates = grasp_candidates(part_pose, self.part_points, obstacles, geometry,
                                      self.gripper_model, self.grasp_params)
        free = [c for c in candidates if c.free]
        outcome.feasible_candidates, outcome.free_candidates = len(candidates), len(free)
        total = int(round(360.0 / self.grasp_params.angle_step_deg))
        part = goal.part_name
        self.write_facts([Fact.unary('hasFreeGrasp', part, 'true' if free else 'false'),
                          Fact.unary('freeGraspRatio', part, ratio_level(len(free) / total))])
        if not candidates:
            outcome.failure_reason = 'too_wide'
            return False, 'the part does not fit between the fingers in any orientation'

        away = self.away_from_robot(part_pose[:3, 3])
        rim_z = geometry.pose[2, 3] + geometry.height
        reachable = []      # (candidate, joint positions at the entry pose, lift paths), best first
        for candidate in candidates[:self.max_candidates]:
            entry = self.entry_joints(candidate, rim_z, away)
            if entry is None:
                continue
            paths = lift_paths(candidate.pose, candidate.hold_distance, away, rim_z, self.part_half_height,
                               self.grasp_params)
            lifts = [p for p in paths if self.robot.solve_ik(p[-1], avoid_collisions=True) is not None]
            if lifts:
                reachable.append((candidate, entry, lifts))
                if len(reachable) == self.max_planned:
                    break
        self.write_facts([Fact.unary('reachable', part, 'true' if reachable else 'false')])
        if not reachable:
            outcome.failure_reason = 'unreachable'
            return False, 'no reachable grasp'

        # Planned motion above the bin, to the first entry configuration that can be reached
        chosen = None
        for candidate, entry, lifts in reachable:
            if self.robot.move_group_joints(entry):
                chosen = candidate
                break
        if chosen is None:
            outcome.failure_reason = 'plan_failed'
            return False, 'no motion above the part'
        self.feedback(handle, PickPart, f'grasp at {chosen.angle_deg:.0f} deg, clearance {chosen.clearance * 1000:.0f} mm')
        way_back = [chosen.pregrasp, self.robot.lookup(self.world_frame, self.robot.tip_link)]
        # Each finger joint moves half of the gap between the pads.
        self.robot.set_gripper(chosen.opening / 2)
        self.feedback(handle, PickPart, 'approaching')
        if not self.robot.move_linear([chosen.pregrasp, chosen.pose]):
            self.retreat(way_back=way_back)
            outcome.failure_reason = 'approach_failed'
            return False, 'straight approach failed'
        self.feedback(handle, PickPart, 'closing the gripper')
        # The fingers close a little narrower than the part; when they stop on it, the gap stays
        # wider than that. In simulation the part is attached first, if it is about as wide between the
        # fingers as planned, and they close to its width; without a part they stay open, as closed on
        # anything else they would push the robot away.
        closed = max(0.0, chosen.width - self.grasp_params.squeeze)
        attached = False
        if self.simulated():
            width = self.set_sim_grasp(True, chosen.width)
            attached = width is not None
            closed = width if attached else closed
        if attached or not self.simulated():
            self.robot.set_gripper(closed / 2, duration_s=2.0)
        if not self.holding_part(closed, attached):
            self.retreat(lifts, way_back)
            outcome.failure_reason = 'empty_grasp'
            return False, 'the fingers closed on nothing'
        self.feedback(handle, PickPart, 'lifting')
        tip_T_part = np.linalg.inv(self.robot.lookup(self.world_frame, self.robot.tip_link)) @ part_pose
        self.lift_out(lifts, way_back)
        if not self.holding_part(closed, attached):
            self.set_sim_grasp(False)
            self.robot.detach_object(HELD_PART)
            self.go_named('reach')
            outcome.failure_reason = 'lost'
            return False, 'the part slipped out while lifting'
        self.holding = part
        self.attach_part(tip_T_part)
        self.feedback(handle, PickPart, 'moving above the table')
        self.go_named('reach')
        return True, f'{part} picked (grasp at {chosen.angle_deg:.0f} deg)'

    def holding_part(self, closed, attached):
        """Whether a part is between the fingers: attached in the simulator, otherwise when the
        fingers stopped on it, wider than the closed gap."""
        if self.simulated():
            return attached
        return self.robot.gripper_opening() > closed + self.grasp_params.squeeze / 2

    def entry_joints(self, candidate, rim_z, away):
        """Joint positions above the bin from which the arm goes down to the grasp in a straight
        line, or None when there are none without collisions.

        The entry pose is the pre-grasp pose raised until the fingertips are above the bin rim,
        leaned about the fingertips away from the robot by the first angle of entry_lean_deg that
        works: pointing straight down that high is often beyond the reach of the arm. The straight
        descent is checked from the joint solution itself, as another solution of the same pose
        may run into a joint limit on the way down."""
        tip = self.gripper_model.finger_tip
        pregrasp = candidate.pregrasp
        tip_z = pregrasp[2, 3] + pregrasp[2, 0] * tip
        raised = lifted(pregrasp, max(0.0, rim_z + self.grasp_params.entry_clearance - tip_z))
        for angle in self.grasp_params.entry_lean_deg:
            joints = self.robot.solve_ik(leaned(raised, tip, away, angle), avoid_collisions=True)
            if joints is not None and self.robot.linear_fraction(joints, [pregrasp, candidate.pose]) >= 0.95:
                return joints
        return None

    def away_from_robot(self, point):
        """Horizontal unit direction from the robot base to a world point."""
        base = self.robot.lookup(self.world_frame, 'base_footprint')[:3, 3]
        direction = np.array([point[0] - base[0], point[1] - base[1], 0.0])
        return direction / max(np.linalg.norm(direction), 1e-6)

    def lift_out(self, paths=(), way_back=()):
        """Take the gripper up and out of a bin: along the first lift path that can be followed
        without collisions (the head looks down into the bin, close to the lifted arm), else back
        along the way the gripper came in (way_back, up to its entry pose above the rim), else
        straight up as far as the arm reaches. The last two are not checked for collisions."""
        for path in paths:
            if self.robot.move_linear(path, avoid_collisions=True, min_fraction=0.9):
                return True
        if way_back and self.robot.move_linear(list(way_back), min_fraction=0.9):
            return True
        try:
            tip = self.robot.lookup(self.world_frame, self.robot.tip_link)
            return self.robot.move_linear([lifted(tip, self.grasp_params.lift_distance)], min_fraction=0.0)
        except Exception:
            return False

    def attach_part(self, tip_T_part):
        """Attach the bounding box of the held part to the gripper in the planning scene, so that the
        arm motions keep it clear of the robot and the tables. tip_T_part: pose of the part in the
        frame of the tip link."""
        link = self.robot.tip_link
        box = tip_T_part.copy()
        box[:3, 3] = tip_T_part[:3, :3] @ self.part_box_centre + tip_T_part[:3, 3]
        if not self.robot.attach_box(HELD_PART, link, box, self.part_box_size, GRIPPER_LINKS):
            self.get_logger().warn('the held part could not be added to the planning scene')

    def retreat(self, paths=(), way_back=()):
        """Leave the bin, open the gripper and go back to the reach pose."""
        self.lift_out(paths, way_back)
        self.set_sim_grasp(False)
        self.robot.detach_object(HELD_PART)
        self.robot.set_gripper(self.gripper_model.max_opening / 2)
        self.go_named('reach')

    # ------------------------------------------------------------------------------------------
    # PlacePart
    # ------------------------------------------------------------------------------------------

    def place_part(self, handle):
        goal = handle.request
        result = PlacePart.Result()
        try:
            with self.busy:
                result.success, result.message = self.place(handle, goal)
        except Exception as error:
            result.success, result.message = False, f'place failed: {error}'
        (handle.succeed if result.success else handle.abort)()
        self.get_logger().info(f'place in {goal.bin_name}: {result.message}')
        return result

    def place(self, handle, goal):
        geometry = self.bin_geometry(goal.bin_name)
        self.add_bin_to_scene(geometry)
        self.feedback(handle, PlacePart, 'looking into the bin')
        self.robot.look_at(geometry.pose[:3, 3])
        time.sleep(1.0)
        if not self.drop_client.wait_for_service(timeout_sec=5.0):
            return False, 'drop point service not available'
        done = threading.Event()
        future = self.drop_client.call_async(FindDropPoint.Request(bin_name=goal.bin_name))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(30.0) or not future.result().success:
            return False, 'no drop point: ' + (future.result().message if future.done() else 'timeout')
        p = future.result().drop_point.point
        # The part is released above the rim, wherever the drop point lies below it, high enough for the
        # held part to clear the rim in any orientation.
        clearance = np.linalg.norm(self.part_box_size) / 2
        rim_z = geometry.pose[2, 3] + geometry.height
        point = np.array([p.x, p.y, max(p.z, rim_z + clearance + 0.03)])
        hold = self.gripper_model.finger_tip - self.grasp_params.tip_below_centre

        # A drop point close to a wall, or beyond the reach of the arm, is moved towards the middle of the bin.
        part = self.holding
        for target in self.drop_targets(point, geometry):
            self.feedback(handle, PlacePart, f'moving above ({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f})')
            if self.release_at(handle, target, hold):
                if part:
                    self.write_facts([Fact.unary('placedIn', part, goal.bin_name)])
                return True, f'{part or "part"} released in {goal.bin_name}'
        return False, 'the drop point is out of reach'

    def drop_targets(self, point, geometry):
        """The drop point kept inside the rim by the size of the held part, then points on the way to the
        centre of the bin and a little beyond it, away from the robot."""
        axes = geometry.pose[:3, :2].T
        centre = geometry.pose[:3, 3].copy()
        centre[2] = point[2]
        margin = np.linalg.norm(self.part_box_size[:2]) / 2

        def inside(target):
            offset = target - centre
            for axis, half in zip(axes, geometry.rim_half):
                limit = max(half - margin, 0.0)
                along = offset @ axis
                offset -= axis * (along - np.clip(along, -limit, limit))
            return centre + offset

        start = inside(point)
        beyond = inside(centre + self.away_from_robot(centre) * 0.1)
        return [start + (centre - start) * t for t in (0.0, 0.5, 1.0)] + [beyond]

    def release_at(self, handle, point, hold):
        """Hold the part above a point and open the gripper; False when no pose there is reachable."""
        for pose in drop_poses(point, self.away_from_robot(point), hold):
            if self.robot.solve_ik(pose, avoid_collisions=True) is None:
                continue
            if not self.robot.move_to_pose(pose):
                continue
            self.feedback(handle, PlacePart, 'releasing')
            self.robot.set_gripper(self.gripper_model.max_opening / 2)
            self.set_sim_grasp(False)
            self.robot.detach_object(HELD_PART)
            self.holding = None
            time.sleep(1.0)
            self.go_named('reach')
            return True
        return False


def main(args=None):
    rclpy.init(args=args)
    node = Manipulation()
    executor = MultiThreadedExecutor(num_threads=6)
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
