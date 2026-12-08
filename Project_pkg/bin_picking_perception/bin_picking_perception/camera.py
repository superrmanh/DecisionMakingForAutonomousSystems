"""Pinhole camera model, rigid transforms and quaternion helpers (pure NumPy, no ROS)."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole intrinsics from the K matrix of a sensor_msgs/CameraInfo (optical frame, metres, pixels)."""
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_camera_info(cls, message):
        """Build from a sensor_msgs/CameraInfo message; raises ValueError on invalid focal lengths."""
        k = [float(v) for v in message.k]
        if k[0] <= 0 or k[4] <= 0:
            raise ValueError('CameraInfo K has non-positive focal lengths')
        return cls(k[0], k[4], k[2], k[5], int(message.width), int(message.height))

    def backproject(self, depth):
        """Back-project a depth image to an organised H x W x 3 cloud in the optical frame.

        depth holds optical Z in metres; NaN pixels stay NaN.
        """
        rows, cols = np.indices(depth.shape, dtype=np.float32)
        x = (cols - self.cx) * depth / self.fx
        y = (rows - self.cy) * depth / self.fy
        return np.stack([x, y, depth], axis=-1).astype(np.float32)

    def project(self, points):
        """Project N x 3 optical-frame points to N x 2 pixel coordinates (u right, v down)."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        z = points[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.fx * points[:, 0] / z + self.cx
            v = self.fy * points[:, 1] / z + self.cy
        return np.stack([u, v], axis=-1)


def pixel_roi(roi, width, height):
    """Convert an ROI to a pixel window (row0, row1, col0, col1), or None for the whole image.

    If every value lies in [0, 1] the ROI is read as fractions of the image size, so one
    setting works for any resolution; otherwise the values are taken as pixel indices.
    """
    if roi is None or not any(roi):
        return None
    if all(0. <= float(v) <= 1. for v in roi):
        r0, r1, c0, c1 = (float(v) for v in roi)
        return (int(round(r0 * height)), int(round(r1 * height)), int(round(c0 * width)), int(round(c1 * width)))
    return tuple(int(v) for v in roi)


def stamp_key(stamp):
    """Hashable (sec, nanosec) key of a builtin_interfaces/Time, for exact stamp matching."""
    return int(stamp.sec), int(stamp.nanosec)


def transform(pose, points):
    """Apply a 4 x 4 rigid transform to N x 3 points; returns N x 3."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    return points @ pose[:3, :3].T + pose[:3, 3]


def invert(pose):
    """Inverse of a 4 x 4 rigid transform."""
    result = np.eye(4)
    result[:3, :3] = pose[:3, :3].T
    result[:3, 3] = -pose[:3, :3].T @ pose[:3, 3]
    return result


def rotation_about(axis, angle):
    """Rotation matrix for a rotation of angle (rad) about axis (Rodrigues formula)."""
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * k @ k


def quaternion_to_matrix(x, y, z, w):
    """Quaternion (x, y, z, w), normalised first, to a 3 x 3 rotation matrix."""
    q = np.array([x, y, z, w], dtype=float)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        raise ValueError('Zero quaternion')
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quaternion(rotation):
    """Rotation matrix to a unit quaternion (x, y, z, w) with w >= 0."""
    m = np.asarray(rotation, dtype=float)
    trace = np.trace(m)
    if trace > 0:
        s = 2 * np.sqrt(trace + 1)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2 * np.sqrt(1 + m[0, 0] - m[1, 1] - m[2, 2])
        q = [s / 4, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = 2 * np.sqrt(1 + m[1, 1] - m[0, 0] - m[2, 2])
        q = [(m[0, 1] + m[1, 0]) / s, s / 4, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = 2 * np.sqrt(1 + m[2, 2] - m[0, 0] - m[1, 1])
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, s / 4, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def pose_from_msg(pose):
    """Convert a geometry_msgs/Pose to a 4 x 4 homogeneous matrix."""
    result = np.eye(4)
    o = pose.orientation
    result[:3, :3] = quaternion_to_matrix(o.x, o.y, o.z, o.w)
    result[:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
    return result


def pose_to_msg(matrix, message):
    """Write a 4 x 4 matrix into a geometry_msgs/Pose message and return the message."""
    message.position.x, message.position.y, message.position.z = (float(v) for v in matrix[:3, 3])
    x, y, z, w = matrix_to_quaternion(matrix[:3, :3])
    message.orientation.x, message.orientation.y = float(x), float(y)
    message.orientation.z, message.orientation.w = float(z), float(w)
    return message


def canonical_spin(pose, axis, reference=(1., 0., 0.)):
    """Spin a pose about a symmetric model axis so the model x axis follows a reference direction.

    Rotation about an axis of symmetry is unobservable; fixing it makes the reported pose
    deterministic. axis is in the model frame, reference is a direction in the parent frame.
    """
    axis = np.asarray(axis, dtype=float)
    rotation = pose[:3, :3]
    world_axis = rotation @ axis
    reference = np.asarray(reference, dtype=float)
    target = reference - world_axis * (reference @ world_axis)
    if np.linalg.norm(target) < 1e-6:
        target = np.array([0., 1., 0.]) - world_axis * world_axis[1]
    target /= np.linalg.norm(target)
    model_x = np.array([1., 0., 0.]) - axis * axis[0]
    if np.linalg.norm(model_x) < 1e-6:
        model_x = np.array([0., 1., 0.]) - axis * axis[1]
    model_x /= np.linalg.norm(model_x)
    current = rotation @ model_x
    angle = np.arctan2(np.cross(current, target) @ world_axis, current @ target)
    result = pose.copy()
    result[:3, :3] = rotation @ rotation_about(axis, angle)
    return result


def unity_to_ros(points):
    """Convert Unity coordinates (x right, y up, z forward, left-handed) to ROS FLU: (z, -x, y)."""
    points = np.asarray(points, dtype=float)
    return np.stack([points[..., 2], -points[..., 0], points[..., 1]], axis=-1)
