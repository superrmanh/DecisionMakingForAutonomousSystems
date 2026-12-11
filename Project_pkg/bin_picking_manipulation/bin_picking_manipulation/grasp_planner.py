"""Grasp candidates for a part lying in a bin (pure NumPy, no ROS).

The gripper is described in its grasping frame (gripper_grasping_frame of TIAGo): x is the
approach direction, y the axis along which the two fingers close, z the width of the fingers.
Candidates approach the part along its own z axis (downwards when the part lies flat) and turn
the gripper about that axis in fixed steps over a full revolution. A candidate is kept when the
part, between the finger pads, is narrower than the open gripper. The fingers are opened only
as wide as the part needs, and the candidates are ranked by the free space between the gripper
(fingers and palm) and the neighbouring parts and bin walls, so the least colliding one comes
first.
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class GripperModel:
    """Open gripper as boxes in the grasping frame (metres)."""
    finger_start: float = -0.006     # finger pads along the approach axis
    finger_tip: float = 0.099
    finger_thickness: float = 0.009
    finger_width: float = 0.050      # extent of a finger along z
    palm_start: float = -0.140       # palm box along the approach axis
    palm_end: float = -0.022
    palm_half_y: float = 0.052
    palm_half_z: float = 0.039
    max_opening: float = 0.088       # gap between the finger pads when fully open

    def boxes(self, opening):
        """(centre, half sizes) of the two fingers and the palm for a given gap between the pads."""
        length = self.finger_tip - self.finger_start
        x = (self.finger_tip + self.finger_start) / 2
        y = opening / 2 + self.finger_thickness / 2
        finger_half = np.array([length / 2, self.finger_thickness / 2, self.finger_width / 2])
        palm_centre = np.array([(self.palm_start + self.palm_end) / 2, 0.0, 0.0])
        palm_half = np.array([(self.palm_end - self.palm_start) / 2, self.palm_half_y, self.palm_half_z])
        return [(np.array([x, y, 0.0]), finger_half), (np.array([x, -y, 0.0]), finger_half),
                (palm_centre, palm_half)]


@dataclass
class GraspParams:
    angle_step_deg: float = 10.0     # rotation step about the approach axis
    side_clearance: float = 0.004    # free space required between the part and each finger pad
    opening_margin: float = 0.008    # extra gap on each side when opening the fingers for the approach
    tip_below_centre: float = 0.012  # fingertips this far past the part centre along the approach
    floor_clearance: float = 0.006   # fingertips at least this far above the bin floor
    min_clearance: float = 0.003     # a candidate with less free space around the gripper collides
    max_tilt_deg: float = 45.0       # parts tilted more than this are approached vertically
    pregrasp_distance: float = 0.08  # start of the straight approach, along the approach axis
    entry_clearance: float = 0.03    # fingertips this far above the bin rim before going down into the bin
    entry_lean_deg: tuple = (0.0, 15.0, 25.0, 35.0)  # leans of the entry pose away from the robot, preferred first
    lift_distance: float = 0.10      # straight retreat after a failed grasp
    squeeze: float = 0.006           # the fingers close this much narrower than the part


@dataclass
class GraspCandidate:
    angle_deg: float                 # rotation about the approach axis
    pose: np.ndarray                 # 4 x 4 world pose of the grasping frame at the grasp
    pregrasp: np.ndarray             # 4 x 4 world pose of the grasping frame before the approach
    width: float                     # part width between the finger pads
    clearance: float                 # smallest distance from the gripper to an obstacle (< 0: overlap)
    opening: float                   # gap between the pads used for the clearance check
    hold_distance: float             # part centre along the approach axis from the grasping frame

    @property
    def free(self):
        return self.clearance >= 0.0


def box_distance(points, centre, half):
    """Signed distance from points (N x 3, box frame axes) to an axis-aligned box (< 0 inside)."""
    d = np.abs(points - centre) - half
    outside = np.linalg.norm(np.maximum(d, 0.0), axis=1)
    inside = np.minimum(d.max(axis=1), 0.0)
    return outside + inside


def approach_axis(part_pose, max_tilt_deg):
    """Unit approach direction in the world: down along the part z axis, or straight down when tilted."""
    up = part_pose[:3, 2]
    if np.degrees(np.arccos(np.clip(up[2], -1.0, 1.0))) > max_tilt_deg:
        up = np.array([0.0, 0.0, 1.0])
    return -up / np.linalg.norm(up)


def plane_basis(axis, hint):
    """Two unit vectors orthogonal to axis, the first as close as possible to hint."""
    u = hint - axis * (hint @ axis)
    if np.linalg.norm(u) < 1e-6:
        u = np.cross(axis, [1.0, 0.0, 0.0])
        if np.linalg.norm(u) < 1e-6:
            u = np.cross(axis, [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    return u, np.cross(axis, u)


def wall_clearance(bin_geometry, points):
    """Smallest distance (world points, N x 3) to the inside of the bin walls; < 0 outside them."""
    local = (points - bin_geometry.pose[:3, 3]) @ bin_geometry.pose[:3, :3]
    hx, hy = bin_geometry.half_extent(local[:, 2])
    inside = np.minimum(hx - np.abs(local[:, 0]), hy - np.abs(local[:, 1]))
    # Only the part of the gripper below the rim can touch a wall.
    below_rim = local[:, 2] < bin_geometry.height
    return float(inside[below_rim].min()) if below_rim.any() else np.inf


def box_corners(centre, half, rotation, origin, samples=3):
    """Points on the surface grid of a box given in the grasping frame, in the world."""
    s = np.linspace(-1.0, 1.0, samples)
    grid = np.array(np.meshgrid(s, s, s)).reshape(3, -1).T
    grid = grid[np.abs(grid).max(axis=1) == 1.0]
    return (centre + grid * half) @ rotation.T + origin


def grasp_candidates(part_pose, part_points, obstacles, bin_geometry, gripper=GripperModel(),
                     params=GraspParams()):
    """All grasp candidates of one part, the collision-free ones first, then by clearance.

    part_pose: 4 x 4 world pose of the part; part_points: N x 3 surface points in the part frame
    (centred on the part); obstacles: M x 3 world points of the other parts; bin_geometry:
    bin_picking_reasoning.predicates.BinGeometry. Candidates where the part does not fit between
    the open fingers are left out.
    """
    world_points = part_points @ part_pose[:3, :3].T + part_pose[:3, 3]
    centre = part_pose[:3, 3]
    approach = approach_axis(part_pose, params.max_tilt_deg)
    first, second = plane_basis(approach, part_pose[:3, 0])

    # Fingertip depth: past the centre, but above the bin floor.
    floor_normal = bin_geometry.pose[:3, 2]
    centre_height = (centre - bin_geometry.pose[:3, 3]) @ floor_normal
    along_floor = max(-(approach @ floor_normal), 1e-3)
    tip_depth = min(params.tip_below_centre, (centre_height - params.floor_clearance) / along_floor)

    near = obstacles
    if len(near):
        near = near[np.linalg.norm(near - centre, axis=1) < 0.25]
    candidates = []
    for angle in np.arange(0.0, 360.0, params.angle_step_deg):
        t = np.radians(angle)
        closing = np.cos(t) * first + np.sin(t) * second
        rotation = np.column_stack([approach, closing, np.cross(approach, closing)])
        origin = centre + approach * (tip_depth - gripper.finger_tip)
        local = (world_points - origin) @ rotation
        slab = local[(local[:, 0] >= gripper.finger_start) & (local[:, 0] <= gripper.finger_tip) &
                     (np.abs(local[:, 2]) <= gripper.finger_width / 2)]
        if not len(slab):
            continue
        low, high = slab[:, 1].min(), slab[:, 1].max()
        width = float(high - low)
        if width + 2 * params.side_clearance > gripper.max_opening:
            continue
        # Centre the fingers on the part between the pads.
        origin = origin + closing * (low + high) / 2
        opening = min(gripper.max_opening, width + 2 * (params.side_clearance + params.opening_margin))
        clearance = np.inf
        boxes = gripper.boxes(opening)
        if len(near):
            local_near = (near - origin) @ rotation
            for box_centre, half in boxes:
                clearance = min(clearance, float(box_distance(local_near, box_centre, half).min()))
        for box_centre, half in boxes[:2]:
            clearance = min(clearance, wall_clearance(bin_geometry, box_corners(box_centre, half, rotation, origin)))
        clearance -= params.min_clearance
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = rotation, origin
        pregrasp = pose.copy()
        pregrasp[:3, 3] = origin - approach * params.pregrasp_distance
        candidates.append(GraspCandidate(float(angle), pose, pregrasp, width, clearance, opening,
                                         gripper.finger_tip - tip_depth))
    candidates.sort(key=lambda c: -c.clearance)
    return candidates


def lifted(pose, distance):
    """The same grasping-frame pose moved straight up in the world."""
    result = pose.copy()
    result[2, 3] += distance
    return result


def rotation_about(axis, angle):
    """Rotation matrix of an angle (rad) about a unit axis."""
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * k @ k


def held_point(pose, hold_distance):
    """World point held between the fingers: along the approach axis of the grasping frame."""
    return pose[:3, 3] + pose[:3, 0] * hold_distance


def leaned(pose, hold_distance, away, angle_deg):
    """Grasping-frame pose turned about the held point so the approach leans towards `away`.

    away: horizontal world direction from the robot to the bin. Leaning the fingers away from the
    robot brings the wrist closer and higher, which extends the reach above a high bin rim.
    """
    approach = pose[:3, 0]
    axis = np.cross(approach, np.asarray(away, float))
    if np.linalg.norm(axis) < 1e-6 or abs(angle_deg) < 1e-6:
        return pose.copy()
    rotation = rotation_about(axis, np.radians(angle_deg))
    centre = held_point(pose, hold_distance)
    result = np.eye(4)
    result[:3, :3] = rotation @ pose[:3, :3]
    result[:3, 3] = centre + rotation @ (pose[:3, 3] - centre)
    return result


def lift_paths(grasp, hold_distance, away, rim_z, part_half_height, params=GraspParams(),
               lean_angles=(35.0, 45.0, 25.0, 55.0)):
    """Straight lifts out of a bin, as lists of waypoints, preferred first.

    Each path first rises straight up by part_half_height + 2 cm, then raises the held part above
    the rim while leaning the approach away from the robot by one of lean_angles.
    """
    first = lifted(grasp, part_half_height + 0.02)
    clear = rim_z + part_half_height + params.min_clearance + 0.03
    paths = []
    for angle in lean_angles:
        top = leaned(first, hold_distance, away, angle)
        rise = max(clear - held_point(top, hold_distance)[2], 0.0)
        paths.append([first, lifted(top, rise)])
    return paths


def drop_poses(point, away, hold_distance, step_deg=45.0, lean_angles=(0.0, 30.0, 45.0, 60.0, 75.0, 90.0)):
    """Grasping-frame poses that hold the part at a world point, from pointing down to leaning
    away from the robot, each turned about the approach axis in steps."""
    poses = []
    for angle in lean_angles:
        for spin in np.arange(0.0, 360.0, step_deg):
            t = np.radians(spin)
            approach = np.array([0.0, 0.0, -1.0])
            closing = np.array([np.cos(t), np.sin(t), 0.0])
            pose = np.eye(4)
            pose[:3, :3] = np.column_stack([approach, closing, np.cross(approach, closing)])
            pose[:3, 3] = np.asarray(point, float) - approach * hold_distance
            poses.append(leaned(pose, hold_distance, away, angle))
    return poses
