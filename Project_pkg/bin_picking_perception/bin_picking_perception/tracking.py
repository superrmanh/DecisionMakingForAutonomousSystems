"""Pose association, symmetry-aware smoothing and spin continuity (no ROS dependencies).

Rotation about a symmetry axis is not observable, so every fit may return the part at a
different spin. The reported frame must not turn while the part does not: each new pose of
a track is turned about its own axis to the spin closest to the previous one. New tracks
start at a canonical spin chosen with a reference direction that is never close to the axis.

Orientation flips must be confirmed: a tracked part observed at the same place with a very
different orientation (more than max_angle, as a wrong fit on a partial view can give) keeps
its orientation and only follows the position until flip_confirm consecutive observations
agree on the new orientation (the part was really turned, e.g. by the gripper).
"""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from .camera import rotation_about
from .ppf import pose_difference


@dataclass
class Track:
    """A tracked object: id, current pose (4 x 4), consecutive hits and last update time (s)."""
    id: str
    pose: np.ndarray
    hits: int
    last_seen: float


def blend_pose(previous, measured, centre, axis=None, alpha=.45):
    """Blend a measured pose into the previous one; centre and rotation are smoothed separately.

    alpha is the weight of the measurement. centre is the model-frame point that is smoothed
    (the model origin may be offset). For axial objects the old frame is parallel-transported
    to the new axis, so the unobservable spin does not make the frame jump.
    """
    old_r, new_r = previous[:3, :3], measured[:3, :3]
    if axis is not None:
        a, b = old_r @ axis, new_r @ axis
        cross = np.cross(a, b)
        length = np.linalg.norm(cross)
        if length > 1e-9:
            delta = rotation_about(cross / length, alpha * np.arctan2(length, a @ b))
        elif a @ b < 0:
            perpendicular = np.eye(3)[np.argmin(np.abs(a))]
            delta = rotation_about(np.cross(a, perpendicular), alpha * np.pi)
        else:
            delta = np.eye(3)
    else:
        delta = Rotation.from_rotvec(
            alpha * Rotation.from_matrix(new_r @ old_r.T).as_rotvec()).as_matrix()
    result = np.eye(4)
    result[:3, :3] = delta @ old_r
    centre_world = ((1 - alpha) * (old_r @ centre + previous[:3, 3]) +
                    alpha * (new_r @ centre + measured[:3, 3]))
    result[:3, 3] = centre_world - result[:3, :3] @ centre
    return result


def _skew(a):
    """3 x 3 cross-product (skew-symmetric) matrix of a vector."""
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


def keep_spin(pose, reference, axis):
    """Turn pose about its model axis to the spin closest to reference (closed form)."""
    if axis is None or reference is None:
        return pose
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    m = reference[:3, :3].T @ pose[:3, :3]
    # trace(M Rot(a, t)) = cos t (tr M - a'Ma) + sin t tr(M [a]x) + a'Ma
    angle = np.arctan2(np.trace(m @ _skew(a)), np.trace(m) - a @ m @ a)
    result = pose.copy()
    result[:3, :3] = pose[:3, :3] @ rotation_about(a, angle)
    return result


def canonical_spin_robust(pose, axis, references=((0., 0., 1.), (1., 0., 0.), (0., 1., 0.))):
    """Fix the spin with the first reference direction (parent frame) more than ~25 deg from the axis."""
    if axis is None:
        return pose
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    world_axis = pose[:3, :3] @ a
    for reference in references:
        reference = np.asarray(reference, float)
        target = reference - world_axis * (reference @ world_axis)
        if np.linalg.norm(target) > .42:   # sin(25 deg)
            break
    target /= np.linalg.norm(target)
    helper = np.eye(3)[np.argmin(np.abs(a))]
    model_x = helper - a * (helper @ a)
    model_x /= np.linalg.norm(model_x)
    current = pose[:3, :3] @ model_x
    angle = np.arctan2(np.cross(current, target) @ world_axis, current @ target)
    result = pose.copy()
    result[:3, :3] = pose[:3, :3] @ rotation_about(a, angle)
    return result


class Tracker:
    """Pose tracker with one-to-one Hungarian matching on position and orientation.

    update() returns only the currently observed tracks. Expired ids never reappear; a miss
    resets the consecutive hit count. Symmetric parts keep their spin from one update to the
    next, also without smoothing. max_distance is in metres, max_angle in rad, timeout in s.
    """
    def __init__(self, prefix, centre, symmetry_axis=None, max_distance=.02,
                 max_angle=np.deg2rad(35), timeout=8., min_hits=2, alpha=.45,
                 spin_references=((0., 0., 1.), (1., 0., 0.), (0., 1., 0.)), flip_confirm=3):
        if not 0 < alpha <= 1 or min_hits < 1 or timeout <= 0:
            raise ValueError('Require 0 < alpha <= 1, min_hits >= 1, timeout > 0')
        if flip_confirm < 1:
            raise ValueError('flip_confirm must be >= 1')
        self.flip_confirm = flip_confirm
        self._turning = {}   # track id -> (orientation seen, consecutive agreeing observations)
        self.prefix, self.centre, self.symmetry_axis = prefix, centre, symmetry_axis
        self.max_distance, self.max_angle = max_distance, max_angle
        self.timeout, self.min_hits, self.alpha = timeout, min_hits, alpha
        self.spin_references = spin_references
        self.tracks, self.next_id = [], 0
        self.last_time = None

    def update(self, poses, now, smooth=True):
        """Associate poses observed at time now (s); returns [(Track, confirmed)] in input order."""
        if self.last_time is not None and now < self.last_time:
            self.tracks.clear()
        self.last_time = now
        self.tracks = [t for t in self.tracks if now - t.last_seen <= self.timeout]
        costs = np.full((len(self.tracks), len(poses)), 1e6)
        for i, track in enumerate(self.tracks):
            for j, pose in enumerate(poses):
                distance, angle = pose_difference(track.pose, pose, self.centre, self.symmetry_axis)
                if distance < self.max_distance:
                    # Partial views can flip an ambiguous orientation while the position still identifies
                    # the same object, so the angle only weakly affects the cost.
                    costs[i, j] = distance / self.max_distance + .15 * angle / np.pi
        matched = {}
        if costs.size:
            rows, cols = linear_sum_assignment(costs)
            matched = {int(j): self.tracks[i] for i, j in zip(rows, cols) if costs[i, j] < 1e6}
        used = {id(t) for t in matched.values()}
        for track in self.tracks:
            if id(track) not in used:
                track.hits = 0
        result = []
        for j, pose in enumerate(poses):
            track = matched.get(j)
            if track is None:
                start = canonical_spin_robust(pose, self.symmetry_axis, self.spin_references)
                track = Track(f'{self.prefix}_{self.next_id}', start.copy(), 0, now)
                self.next_id += 1
                self.tracks.append(track)
            track.pose = self._follow(track, keep_spin(pose, track.pose, self.symmetry_axis), smooth)
            track.hits += 1
            track.last_seen = now
            result.append((track, track.hits >= self.min_hits))
        return result

    def _follow(self, track, pose, smooth):
        """New pose of a track from a matched observation whose spin was already aligned.

        A large orientation change is accepted only after flip_confirm agreeing observations;
        until then the old orientation is held at the observed position.
        """
        _, angle = pose_difference(track.pose, pose, self.centre, self.symmetry_axis)
        if angle < self.max_angle:
            self._turning.pop(track.id, None)
            return self._follow_pose(track, pose, smooth)
        seen, count = self._turning.get(track.id, (None, 0))
        agrees = seen is not None and pose_difference(seen, pose, self.centre, self.symmetry_axis)[1] < self.max_angle
        count = count + 1 if agrees else 1
        if count >= self.flip_confirm:
            self._turning.pop(track.id, None)
            return pose.copy()
        self._turning[track.id] = (pose.copy(), count)
        # Hold the orientation at the observed position of the model centre (may be off the origin).
        held = track.pose.copy()
        held[:3, 3] = pose[:3, :3] @ self.centre + pose[:3, 3] - held[:3, :3] @ self.centre
        if smooth and track.hits:
            return blend_pose(track.pose, held, self.centre, self.symmetry_axis, self.alpha)
        return held

    def _follow_pose(self, track, pose, smooth):
        """Smoothed pose for an observation that agrees with the track orientation."""
        # Do not average across a large orientation change.
        _, angle = pose_difference(track.pose, pose, self.centre, self.symmetry_axis)
        if smooth and track.hits and angle < self.max_angle:
            return blend_pose(track.pose, pose, self.centre, self.symmetry_axis, self.alpha)
        return pose.copy()
