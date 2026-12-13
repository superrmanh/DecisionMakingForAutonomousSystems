"""Bin inspector: detects the parts inside a bin with the head camera and stores what it sees.

The bin pose comes from its TF frame (published once the robot has found the bin) and its inner
size from perception.yaml; the camera only has to find the parts.

Services
  /bin_picking/inspect_bin (InspectBin): detect the parts in a bin, update their tracks, write
      the symbolic description of the bin to the knowledge base and publish the parts.
  /bin_picking/find_drop_point (FindDropPoint): centre of the emptiest floor region of a bin.
Topics
  /bin_picking/parts (PartArray): parts of the last inspected bin.
  TF: one frame per tracked part, named after the part (alucast_<n>), in the world frame.
  /bin_picking/part_markers (MarkerArray): mesh and name of every tracked part, for RViz.
"""
from collections import deque
import os
import threading
import time

import numpy as np
import yaml

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

from bin_picking_interfaces.msg import Part, PartArray
from bin_picking_interfaces.srv import FindDropPoint, InspectBin
from bin_picking_reasoning.knowledge_base import Fact, KnowledgeBase
from bin_picking_reasoning.predicates import BinGeometry, PartObservation, PredicateParams, bin_predicates

from .box_boundary import BOX_DEFAULTS
from .camera import Intrinsics, matrix_to_quaternion, pose_to_msg, quaternion_to_matrix
from .depth import decode_depth
from .drop_point import find_drop_point, geometry_from_box_world
from .kalman import Detection, KalmanParams, TrackManager
from .parts import read_catalogue
from .registration import MultiDetector
from .verify import depth_check

PART_PREFIX = 'alucast_'

# Fluents written by the inspector; the ones about a part are replaced at every inspection.
BIN_FLUENTS = ('inspected', 'alucastCount')
PART_FLUENTS = ('inBin', 'inCorner', 'nearWall', 'inMiddle', 'onFloor', 'topMost', 'flat', 'tilted',
                'onSide', 'occluded', 'stableTrack', 'touching', 'obstructedBy')


def transform_to_matrix(transform):
    """4 x 4 matrix of a geometry_msgs/Transform."""
    t, q = transform.translation, transform.rotation
    matrix = np.eye(4)
    matrix[:3, :3] = quaternion_to_matrix(q.x, q.y, q.z, q.w)
    matrix[:3, 3] = (t.x, t.y, t.z)
    return matrix


def translation(z):
    matrix = np.eye(4)
    matrix[2, 3] = z
    return matrix


class BinInspector(Node):

    def __init__(self):
        super().__init__('bin_inspector')
        share = get_package_share_directory('bin_picking_perception')
        config_file = self.declare_parameter('config_file', os.path.join(share, 'config', 'perception.yaml')).value
        catalogue = self.declare_parameter('catalogue_file', os.path.join(share, 'config', 'parts.yaml')).value
        self.world_frame = self.declare_parameter('world_frame', 'map').value
        self.settle_s = self.declare_parameter('settle_s', 1.0).value
        self.drop_frames = self.declare_parameter('drop_frames', 3).value
        self.capture_timeout_s = self.declare_parameter('capture_timeout_s', 10.0).value
        depth_topic = self.declare_parameter('depth_topic', '/head_front_camera/depth/image_raw').value
        info_topic = self.declare_parameter('info_topic', '/head_front_camera/depth/camera_info').value

        with open(config_file) as stream:
            config = yaml.safe_load(stream)
        self.bins = config['bins']
        self.drop_config = config.get('drop_point', {})
        self.min_visible_fraction = float(config.get('min_visible_fraction', 0.0))
        self.predicate_params = PredicateParams(**config.get('predicates', {}))
        self.tracks = TrackManager(KalmanParams.from_mapping(config.get('tracking', {})))

        classes = read_catalogue(catalogue, logger=self.get_logger().info)
        templates = [(c.load(), c.overrides) for c in classes]
        self.template = templates[0][0]
        self.model_points = self.template.subsample(0.004)[0]
        self.check_points, self.check_normals = self.template.subsample(0.003)
        self.detector = MultiDetector(templates, config=config.get('detector', {}), parallel=False)
        self.box_config = {**BOX_DEFAULTS, **self.detector.config}

        self.kb = KnowledgeBase(self,
                                self.declare_parameter('kb_get_service', '/kb/get_fluent_assertions').value,
                                self.declare_parameter('kb_update_service', '/kb/update_kb').value)
        self.written = {}            # bin name -> facts written by its last inspection
        self.floors = {}             # bin name -> world pose of its floor at its last inspection
        self.part_bins = {}          # part name -> bin it was last seen in
        self.part_poses = {}         # part name -> 4 x 4 world pose
        self.lock = threading.Lock()

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        sensors = ReentrantCallbackGroup()
        self.frames = deque(maxlen=max(self.drop_frames, 1))
        self.info = None
        self.create_subscription(Image, depth_topic, self.frames.append, 2, callback_group=sensors)
        self.create_subscription(CameraInfo, info_topic, self.store_info, 2, callback_group=sensors)
        self.parts_pub = self.create_publisher(PartArray, '/bin_picking/parts', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/bin_picking/part_markers', 2)
        self.part_mesh = self.declare_parameter(
            'part_mesh', 'package://tiago_bin_picking/models/alucast_part/meshes/alucast_part.stl').value
        services = MutuallyExclusiveCallbackGroup()
        self.create_service(InspectBin, '/bin_picking/inspect_bin', self.inspect, callback_group=services)
        self.create_service(FindDropPoint, '/bin_picking/find_drop_point', self.drop_point,
                            callback_group=services)
        self.create_timer(0.1, self.publish_part_frames, callback_group=sensors)
        self.get_logger().info(f'Bin inspector ready, bins: {", ".join(self.bins)}')

    def store_info(self, msg):
        self.info = Intrinsics.from_camera_info(msg)

    # ------------------------------------------------------------------------------------------
    # Inputs
    # ------------------------------------------------------------------------------------------

    def capture(self, count):
        """The newest `count` depth frames taken after the head has settled, with the camera pose."""
        start = self.get_clock().now() + Duration(seconds=self.settle_s)
        deadline = time.monotonic() + self.capture_timeout_s
        while time.monotonic() < deadline:
            fresh = [m for m in list(self.frames) if Time.from_msg(m.header.stamp) >= start]
            if len(fresh) >= count and self.info is not None:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError('no depth frames from the camera')
        stamp = fresh[-1].header.stamp
        # Camera frames can arrive ahead of TF under simulation load. Keep the image timestamp
        # and wait for its transform within the original capture budget.
        remaining = max(0.0, deadline - time.monotonic())
        transform = self.tf_buffer.lookup_transform(self.world_frame, fresh[-1].header.frame_id, Time.from_msg(stamp),
                                                    timeout=Duration(seconds=remaining))
        depth = np.nanmedian(np.stack([decode_depth(m) for m in fresh[-count:]]), axis=0) if count > 1 \
            else decode_depth(fresh[-1])
        return depth, transform_to_matrix(transform.transform), stamp

    def bin_floor(self, bin_name):
        """World pose of the centre of the inner floor of a bin, from its TF frame."""
        if bin_name not in self.bins:
            raise ValueError(f'unknown bin {bin_name}')
        transform = self.tf_buffer.lookup_transform(self.world_frame, bin_name, Time(),
                                                    timeout=Duration(seconds=1.0))
        return transform_to_matrix(transform.transform) @ translation(self.bins[bin_name]['floor_offset'])

    def geometry(self, bin_name, floor, camera):
        """Bin in the camera optical frame (box_boundary.BoxGeometry) and in the world (BinGeometry)."""
        spec = self.bins[bin_name]
        floor_half = np.asarray(spec['floor_size'], float) / 2
        rim_half = np.asarray(spec['rim_size'], float) / 2
        height = float(spec['height'])
        entries = [dict(category='bin_bottom', T=floor, lo=[*-floor_half, 0.], hi=[*floor_half, height]),
                   dict(category='bin_top', T=floor, lo=[*-rim_half, 0.], hi=[*rim_half, height])]
        return (geometry_from_box_world(entries, camera),
                BinGeometry(bin_name, floor, tuple(floor_half), tuple(rim_half), height))

    # ------------------------------------------------------------------------------------------
    # Inspection
    # ------------------------------------------------------------------------------------------

    def inspect(self, request, response):
        try:
            count = self.inspect_bin(request.bin_name)
            response.success, response.part_count = True, count
            response.message = f'{count} parts in {request.bin_name}'
        except Exception as error:
            response.success, response.message = False, f'inspection failed: {error}'
            self.get_logger().error(response.message)
            return response
        self.get_logger().info(response.message)
        return response

    def inspect_bin(self, bin_name):
        floor = self.bin_floor(bin_name)
        depth, camera, stamp = self.capture(1)
        box, geometry = self.geometry(bin_name, floor, camera)
        boundary = box.boundary(self.box_config)
        boundary.known = True
        detections, _ = self.detector.detect(depth, self.info, boundary=boundary)
        now = Time.from_msg(stamp).nanoseconds * 1e-9

        measured = []
        for d in detections:
            # A pose that explains only a small visible patch is usually a wrong fit under the pile.
            check = depth_check(d.pose, self.check_points, self.check_normals, depth, self.info)
            if check.support_ratio < self.min_visible_fraction:
                continue
            measured.append(Detection('', d.class_id, camera @ d.pose, self.template.bbox_center,
                                      self.template.bbox_size, d.score, d.fitness, d.rmse, len(d.inliers)))
        visible = {}
        with self.lock:
            self.follow_bin(bin_name, floor)
            tracks = self.tracks.step(measured, now)
            for track in tracks:
                if track.updated:
                    name = self.part_name(track)
                    self.part_bins[name] = bin_name
                    pose_cam = np.linalg.inv(camera) @ track.pose()
                    check = depth_check(pose_cam, self.check_points, self.check_normals, depth, self.info)
                    visible[name] = check.support_ratio
            # Parts of this bin that were not seen again have been picked or have fallen out.
            gone = [t for t in tracks if not t.updated and self.part_bins.get(self.part_name(t)) == bin_name]
            for track in gone:
                self.forget(track)
            self.part_poses = {self.part_name(t): t.pose() for t in self.tracks.tracks.values()}
            seen = [t for t in self.tracks.tracks.values() if t.updated]

        observations = [PartObservation(self.part_name(t), t.pose(), visible[self.part_name(t)], t.hits,
                                        t.sigma_m()) for t in seen]
        facts = bin_predicates(geometry, observations, self.model_points, self.predicate_params)
        self.store(bin_name, facts)
        self.publish_parts(bin_name, floor, geometry, seen, visible, stamp)
        return sum(1 for f in facts if f.name == 'inBin')

    def follow_bin(self, bin_name, floor):
        """Move the tracks of a bin along with its frame, which is published again with respect to
        the robot when the odometry has drifted, so that the parts keep their names."""
        if bin_name in self.floors:
            shift = floor @ np.linalg.inv(self.floors[bin_name])
            for track in self.tracks.tracks.values():
                if self.part_bins.get(self.part_name(track)) == bin_name:
                    track.R = shift[:3, :3] @ track.R
                    track.c = shift[:3, :3] @ track.c + shift[:3, 3]
        self.floors[bin_name] = floor

    @staticmethod
    def part_name(track):
        """Knowledge-base name of a track: alucast_<n>, numbered from 1 in order of discovery."""
        return f'{PART_PREFIX}{int(track.id.rsplit("_t", 1)[1]) + 1}'

    def forget(self, track):
        name = self.part_name(track)
        del self.tracks.tracks[track.id]
        self.part_bins.pop(name, None)

    def store(self, bin_name, facts):
        """Replace the facts of the previous inspection of this bin with the new ones."""
        old = self.written.get(bin_name)
        if old is None:
            old = self.stored_facts(bin_name)
        self.kb.replace(old, facts)
        self.written[bin_name] = set(facts)

    def stored_facts(self, bin_name):
        """Facts about a bin and its parts left in the knowledge base by an earlier run."""
        facts = self.kb.facts()
        parts = {f.object for f in facts if f.name == 'inBin' and f.value == bin_name}
        return {f for f in facts
                if (f.name in BIN_FLUENTS and f.object == bin_name)
                or (f.name in PART_FLUENTS and (f.object in parts or f.other in parts))}

    def publish_parts(self, bin_name, floor, geometry, tracks, visible, stamp):
        msg = PartArray()
        msg.header.frame_id, msg.header.stamp = self.world_frame, stamp
        msg.bin_name = bin_name
        pose_to_msg(floor, msg.bin_pose)
        msg.bin_floor_size.x, msg.bin_floor_size.y = (2 * v for v in geometry.floor_half)
        msg.bin_rim_size.x, msg.bin_rim_size.y = (2 * v for v in geometry.rim_half)
        msg.bin_floor_size.z = msg.bin_rim_size.z = geometry.height
        for track in tracks:
            name = self.part_name(track)
            part = Part(name=name, class_id=track.class_id, score=float(track.detection['score']),
                        position_sigma=track.sigma_m(), rotation_sigma=track.sigma_deg(),
                        visible_fraction=float(visible[name]), hits=int(track.hits))
            pose_to_msg(track.pose(), part.pose)
            msg.parts.append(part)
        self.parts_pub.publish(msg)

    def publish_part_frames(self):
        with self.lock:
            poses = dict(self.part_poses)
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for name, pose in poses.items():
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.world_frame, name
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (
                float(v) for v in pose[:3, 3])
            x, y, z, w = matrix_to_quaternion(pose[:3, :3])
            t.transform.rotation.x, t.transform.rotation.y = float(x), float(y)
            t.transform.rotation.z, t.transform.rotation.w = float(z), float(w)
            transforms.append(t)
        if transforms:
            self.tf_broadcaster.sendTransform(transforms)
            self.marker_pub.publish(self.part_markers(transforms))

    def part_markers(self, transforms):
        """Mesh and name of every tracked part at its frame, for RViz."""
        markers = MarkerArray()
        markers.markers.append(Marker(action=Marker.DELETEALL))
        for i, t in enumerate(transforms):
            for kind in (Marker.MESH_RESOURCE, Marker.TEXT_VIEW_FACING):
                marker = Marker(type=kind, ns='parts' if kind == Marker.MESH_RESOURCE else 'names',
                                id=i, action=Marker.ADD)
                marker.header.frame_id, marker.header.stamp = t.child_frame_id, t.header.stamp
                marker.pose.orientation.w = 1.0
                if kind == Marker.MESH_RESOURCE:
                    marker.mesh_resource = self.part_mesh
                    marker.scale.x = marker.scale.y = marker.scale.z = 1.0
                    marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.95, 0.55, 0.1, 0.9
                else:
                    marker.text = t.child_frame_id
                    marker.pose.position.z = 0.06
                    marker.scale.z = 0.03
                    marker.color.r = marker.color.g = marker.color.b = marker.color.a = 1.0
                markers.markers.append(marker)
        return markers

    # ------------------------------------------------------------------------------------------
    # Drop point
    # ------------------------------------------------------------------------------------------

    def drop_point(self, request, response):
        try:
            floor = self.bin_floor(request.bin_name)
            depth, camera, stamp = self.capture(self.drop_frames)
            box, _ = self.geometry(request.bin_name, floor, camera)
            answer = find_drop_point(box, depth, self.info, camera, self.drop_config)
        except Exception as error:
            response.success, response.message = False, f'drop point failed: {error}'
            self.get_logger().error(response.message)
            return response
        response.drop_point.header.frame_id, response.drop_point.header.stamp = self.world_frame, stamp
        if answer['ok']:
            x, y, _ = answer['centre_world']
            response.drop_point.point.x, response.drop_point.point.y = x, y
            response.drop_point.point.z = answer['drop_z']
            response.free_radius = answer['clearance_m']
            response.success = True
            response.message = (f'free region of {answer["region_area_m2"] * 1e4:.0f} cm2, '
                                f'clearance {answer["clearance_m"] * 100:.1f} cm')
        elif answer['fallback_world'] is not None:
            x, y, _ = answer['fallback_world']
            response.drop_point.point.x, response.drop_point.point.y = x, y
            response.drop_point.point.z = answer['fallback_drop_z']
            response.success = True
            response.message = f'{answer["why"]}: lowest area used instead'
        else:
            response.success = False
            response.message = f'{answer["why"]} {answer["detail"]}'.strip()
        self.get_logger().info(f'drop point in {request.bin_name}: {response.message}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = BinInspector()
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
