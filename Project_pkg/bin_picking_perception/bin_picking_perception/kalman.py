"""Pose tracks of parts as switching Kalman filters (no ROS dependencies); one track = one part.

Unlike tracking.Tracker (fixed gain, no uncertainty), each track keeps a covariance, so the
association gate grows while a part is unseen and consumers get position/rotation sigmas.
A track has two modes:
- resting: the pose in the world frame. State: the model centre c (c = R @ bbox_center + t;
  the model origin may lie off the part) and orientation R, covariance P 6 x 6 (position;
  rotation error as a world rotation vector applied on the left, i.e. an error state on
  SO(3)). Constant-pose prediction; the measurements are detections.
- held: the camera is rigid with the gripper, so a held part does not move in the image. The
  pose is kept in the camera optical frame (T_cam_part, P_held) and measured by registering
  the part in that frame.
Association is per class with the Hungarian method on centre distance / gate + 0.15 angle / pi,
with a gate that follows the predicted uncertainty. Axially symmetric parts have an
unobservable spin: it starts canonical and is kept (tracking.keep_spin), and an update only
turns the axis direction. A large orientation change (a wrong fit on a partial view, or a
part really turned over) moves only the position until flip_confirm consecutive observations
agree on it.
"""
from dataclasses import dataclass, field, fields

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from .camera import invert
from .ppf import pose_difference
from .tracking import canonical_spin_robust, keep_spin

# KalmanParams fields that must be integers.
_INTEGERS = ('min_hits', 'flip_confirm')


@dataclass
class KalmanParams:
    """Noises, gates and lifecycle settings.

    Sigmas are in metres and radians unless the name says deg; process noises q_* are per sqrt(s).
    """
    # Noise values and initial sigmas are nominal and should be tuned on recorded data.
    q_pos: float = .001                  # process noise of a resting part (drift)
    q_rot: float = np.deg2rad(.5)
    r_pos: float = .004                  # measurement noise of one detection
    r_rot: float = np.deg2rad(4.)
    gate_sigma: float = 3.               # gate radius: gate_sigma * sigma of (predicted - detected centre), ...
    gate_min_m: float = .03              # ... clipped to [gate_min_m, gate_max_m]
    gate_max_m: float = .05
    min_hits: int = 1                    # detections before a track is confirmed
    track_timeout_s: float = 10.         # a resting track unseen this long (s) is dropped
    clock_back_s: float = 5.             # a larger step back in time (s) resets resting tracks; a smaller one is a late frame
    max_flip_deg: float = 35.            # an orientation further than this from the track ...
    flip_confirm: int = 3                # ... is accepted after this many consecutive agreeing observations
    q_pos_held: float = .002             # held (camera frame): the part may slip in the gripper
    q_rot_held: float = np.deg2rad(1.)
    r_pos_held: float = .003             # one accepted registration of the held part
    r_rot_held: float = np.deg2rad(3.)
    held_init_sigma_m: float = .01       # initial held sigma: closing the gripper may have pushed the part
    held_init_sigma_deg: float = 10.
    release_sigma_m: float = .03         # sigma after release: placed or dropped near the gripper
    release_sigma_deg: float = 30.

    def __post_init__(self):
        """Validate that every value is finite and non-negative and the limits are consistent."""
        for f in fields(self):
            value = getattr(self, f.name)
            if not np.isfinite(value) or value < 0:
                raise ValueError(f'{f.name} must be finite and >= 0, got {value!r}')
        if min(self.r_pos, self.r_rot, self.r_pos_held, self.r_rot_held, self.held_init_sigma_m,
               self.held_init_sigma_deg, self.release_sigma_m, self.release_sigma_deg, self.track_timeout_s) <= 0:
            raise ValueError('measurement noises, initial sigmas and track_timeout_s must be > 0')
        if self.gate_min_m > self.gate_max_m:
            raise ValueError('gate_min_m must be <= gate_max_m')
        if self.min_hits < 1 or self.flip_confirm < 1 or not 0 < self.max_flip_deg <= 180:
            raise ValueError('min_hits and flip_confirm must be >= 1, max_flip_deg in (0, 180]')

    @classmethod
    def from_mapping(cls, m):
        """Build from flat keys (ROS parameters, YAML); missing keys keep defaults, unknown keys raise ValueError."""
        unknown = sorted(set(m) - {f.name for f in fields(cls)})
        if unknown:
            raise ValueError(f'unknown Kalman parameters: {unknown}')
        values = {}
        for key, value in m.items():
            try:
                value = float(value)
            except (TypeError, ValueError):
                raise ValueError(f'{key} must be a number, got {value!r}') from None
            if key in _INTEGERS:
                if not value.is_integer():
                    raise ValueError(f'{key} must be an integer, got {value}')
                value = int(value)
            values[key] = value
        return cls(**values)


@dataclass
class Detection:
    """One detector output with its pose in the world frame (fields of a DetectedObject message)."""
    source_id: str                       # detector id, e.g. 'alu_cast_7'
    class_id: str
    pose: np.ndarray                     # 4 x 4 model -> world
    bbox_center: np.ndarray = field(default_factory=lambda: np.zeros(3))   # model frame, metres
    bbox_size: np.ndarray = field(default_factory=lambda: np.zeros(3))
    score: float = 0.
    fitness: float = 0.
    rmse: float = 0.
    inlier_count: int = 0
    symmetry_axis: np.ndarray = None     # model frame; None (or zero): not axially symmetric
    symmetry: int = 0                    # symmetry enum of the message (0 = none, otherwise axial)

    def __post_init__(self):
        self.pose = np.asarray(self.pose, float)
        self.bbox_center = np.asarray(self.bbox_center, float)
        self.bbox_size = np.asarray(self.bbox_size, float)
        self.symmetry_axis = _unit(self.symmetry_axis)


def _unit(axis):
    """Unit vector of axis, or None for None or a zero vector."""
    if axis is None:
        return None
    axis = np.asarray(axis, float)
    norm = np.linalg.norm(axis)
    return axis / norm if norm > 1e-9 else None


def _centre(pose, centre):
    """Position of the model centre in the pose's parent frame."""
    return pose[:3, :3] @ centre + pose[:3, 3]


def _pose(R, c, centre):
    """4 x 4 pose from the orientation R and the position c of the model centre."""
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = R, c - R @ centre
    return pose


def _diag(sigma_m, sigma_rad):
    """6 x 6 diagonal covariance from a position sigma (m) and a rotation sigma (rad)."""
    return np.diag([sigma_m ** 2] * 3 + [sigma_rad ** 2] * 3)


def _noise(Rm, sigma_m, sigma_rad):
    """Measurement covariance: the given 6 x 6 matrix (or 6 variances), else the default sigmas."""
    if Rm is None:
        return _diag(sigma_m, sigma_rad)
    Rm = np.asarray(Rm, float)
    return np.diag(Rm) if Rm.ndim == 1 else Rm


def _summary(detection):
    """Detection message fields as plain Python types (for DetectedObject or JSON)."""
    axis = detection.symmetry_axis
    return {'bbox_center': [float(v) for v in detection.bbox_center],
            'bbox_size': [float(v) for v in detection.bbox_size],
            'score': float(detection.score), 'fitness': float(detection.fitness), 'rmse': float(detection.rmse),
            'inlier_count': int(detection.inlier_count), 'symmetry': int(detection.symmetry),
            'symmetry_axis': None if axis is None else axis.tolist()}


def _correct(c, R, P, c_z, R_z, Rm, axis=None, position_only=False):
    """Error-state Kalman update of (c, R, P) with a measured centre and orientation.

    nu = [c_z - c, log(R_z R^T)], K = P H^T S^-1, c += dx[:3], R = exp(dx[3:]) R, Joseph form.
    With axis (unit vector in the state frame) the component of the rotation innovation and
    correction about it is removed: for an axially symmetric part only the axis direction is
    observed and an update never turns the spin. position_only updates the centre only.
    Returns the new (c, R, P).
    """
    nu = np.concatenate([c_z - c, Rotation.from_matrix(R_z @ R.T).as_rotvec()])
    if axis is not None:
        nu[3:] -= (nu[3:] @ axis) * axis
    H = np.eye(6)[:3 if position_only else 6]
    noise = H @ Rm @ H.T
    K = np.linalg.solve(H @ P @ H.T + noise, H @ P).T
    dx = K @ (H @ nu)
    if axis is not None:
        dx[3:] -= (dx[3:] @ axis) * axis
    R = (Rotation.from_rotvec(dx[3:]) * Rotation.from_matrix(R)).as_matrix()
    A = np.eye(6) - K @ H
    P = A @ P @ A.T + K @ noise @ K.T
    return c + dx[:3], R, (P + P.T) / 2


class PoseTrack:
    """One physical part (see the module docstring).

    hits: detections matched over its life; misses: consecutive frames without one; updated:
    matched or created by the last TrackManager.step (never for a held track); confirmed:
    hits >= min_hits. c, R, P hold the resting state; T_cam_part, P_held the held state.
    """

    def __init__(self, track_id, detection, now, params=None):
        self.params = params or KalmanParams()
        p = self.params
        self.id = track_id
        self.class_id = detection.class_id
        self.centre = detection.bbox_center.copy()
        self.symmetry_axis = detection.symmetry_axis
        # The spin of an axial part starts canonical; the measured centre does not depend on it.
        self.R = canonical_spin_robust(detection.pose, self.symmetry_axis)[:3, :3].copy()
        self.c = _centre(detection.pose, self.centre)
        self.P = _diag(p.r_pos, p.r_rot)
        self.mode = 'resting'
        self.hits, self.misses = 1, 0
        self.first_seen = self.last_seen = float(now)
        self.updated, self.confirmed = True, self.hits >= p.min_hits
        self.source_id = detection.source_id
        self.detection = _summary(detection)
        self.released, self.released_at = False, None
        self.T_cam_part, self.P_held = None, None
        self._turning = None             # (far orientation seen, as a pose; consecutive agreeing observations)

    def pose(self):
        """4 x 4 model -> world (when held: the last world pose computed by world_pose())."""
        return _pose(self.R, self.c, self.centre)

    def world_pose(self, T_W_cam):
        """4 x 4 model -> world pose.

        Held: T_W_cam @ T_cam_part (None without the camera pose), also stored as the last world
        pose so that TrackManager.step recognises detections of the held part. Resting: pose().
        """
        if self.mode != 'held':
            return self.pose()
        if T_W_cam is None:
            return None
        pose = np.asarray(T_W_cam, float) @ self.T_cam_part
        self.R, self.c = pose[:3, :3].copy(), _centre(pose, self.centre)
        return pose

    def covariance(self, T_W_cam=None):
        """6 x 6 covariance in the world frame: P; when held, P_held rotated by the camera orientation.

        Returns None for a held track without T_W_cam.
        """
        if self.mode != 'held':
            return self.P.copy()
        if T_W_cam is None:
            return None
        turn = np.kron(np.eye(2), np.asarray(T_W_cam, float)[:3, :3])
        return turn @ self.P_held @ turn.T

    def _active(self):
        """Covariance of the current mode (P_held when held, else P)."""
        return self.P_held if self.mode == 'held' else self.P

    def sigma_m(self):
        """Position sigma (m) along the most uncertain direction."""
        return float(np.sqrt(np.linalg.eigvalsh(self._active()[:3, :3])[-1]))

    def sigma_deg(self):
        """Rotation sigma (deg) about the most uncertain axis."""
        return float(np.degrees(np.sqrt(np.linalg.eigvalsh(self._active()[3:, 3:])[-1])))

    def gate_radius(self):
        """Association gate radius (m) for the model centre of a detection."""
        p = self.params
        spread = np.linalg.eigvalsh(self._active()[:3, :3])[-1] + p.r_pos ** 2
        return float(np.clip(p.gate_sigma * np.sqrt(spread), p.gate_min_m, p.gate_max_m))

    def predict(self, dt):
        """Constant-pose prediction: the covariance grows by q^2 dt (held: q_pos_held / q_rot_held, camera frame)."""
        p, dt = self.params, max(float(dt), 0.)
        if self.mode == 'held':
            self.P_held = self.P_held + _diag(p.q_pos_held, p.q_rot_held) * dt
        else:
            self.P = self.P + _diag(p.q_pos, p.q_rot) * dt

    def update(self, T_meas, Rm=None):
        """Resting update with a detection at T_meas (4 x 4, world).

        Rm is a 6 x 6 covariance or 6 variances; default diag(r_pos^2, r_rot^2).
        """
        if self.mode != 'resting':
            raise ValueError(f'{self.id} is held: update_held() takes its measurements')
        p = self.params
        self.c, self.R, self.P = self._measure(self.c, self.R, self.P, T_meas, _noise(Rm, p.r_pos, p.r_rot),
                                               p.r_rot ** 2)

    def enter_held(self, T_W_cam, sigma_m=None, sigma_deg=None):
        """Switch to held: from now on the pose is kept in the camera frame of T_W_cam (4 x 4, world).

        The held covariance starts at the given sigmas (default held_init_sigma_m / _deg).
        """
        if T_W_cam is None:
            raise ValueError('enter_held needs the camera pose')
        p = self.params
        self.T_cam_part = invert(np.asarray(T_W_cam, float)) @ self.pose()
        self.P_held = _diag(p.held_init_sigma_m if sigma_m is None else sigma_m,
                            np.deg2rad(p.held_init_sigma_deg if sigma_deg is None else sigma_deg))
        self.mode = 'held'
        self.released, self.released_at = False, None
        self._turning = None

    def update_held(self, T_cam_meas, Rm=None):
        """Held update with a registration at T_cam_meas (4 x 4, camera optical frame).

        Rm defaults to diag(r_pos_held^2, r_rot_held^2).
        """
        if self.mode != 'held':
            raise ValueError(f'{self.id} is not held')
        p = self.params
        c, R, self.P_held = self._measure(_centre(self.T_cam_part, self.centre), self.T_cam_part[:3, :3],
                                          self.P_held, T_cam_meas, _noise(Rm, p.r_pos_held, p.r_rot_held),
                                          np.deg2rad(p.held_init_sigma_deg) ** 2)
        self.T_cam_part = _pose(R, c, self.centre)

    def leave_held(self, T_W_cam, now, sigma_m=None, sigma_deg=None):
        """Switch back to resting at T_W_cam @ T_cam_part (without the camera pose: the last world pose).

        The covariance is reset to the release sigmas, as for a part that may have fallen.
        released / released_at mark the track and the timeout runs from now, so a detection near
        there within track_timeout_s keeps the track.
        """
        if self.mode != 'held':
            raise ValueError(f'{self.id} is not held')
        p = self.params
        self.world_pose(T_W_cam)
        self.P = _diag(p.release_sigma_m if sigma_m is None else sigma_m,
                       np.deg2rad(p.release_sigma_deg if sigma_deg is None else sigma_deg))
        self.mode = 'resting'
        self.T_cam_part, self.P_held = None, None
        self.released, self.released_at = True, float(now)
        self.last_seen, self.misses = float(now), 0
        self._turning = None

    def _measure(self, c, R, P, T_meas, Rm, rotation_variance):
        """Spin alignment, flip handling and update of the state (c, R, P) from a measured pose.

        T_meas is in the state's frame; rotation_variance is the initial rotation variance of the
        mode, applied when a flip is confirmed. Returns the new (c, R, P).
        """
        T_meas = np.asarray(T_meas, float)
        c_z = _centre(T_meas, self.centre)
        state = _pose(R, c, self.centre)
        T_meas = keep_spin(T_meas, state, self.symmetry_axis)
        axis = None if self.symmetry_axis is None else R @ self.symmetry_axis
        limit = np.deg2rad(self.params.max_flip_deg)
        if pose_difference(state, T_meas, self.centre, self.symmetry_axis)[1] <= limit:
            self._turning = None
            return _correct(c, R, P, c_z, T_meas[:3, :3], Rm, axis)
        seen, count = self._turning or (None, 0)
        agrees = seen is not None and pose_difference(seen, T_meas, self.centre, self.symmetry_axis)[1] <= limit
        count = count + 1 if agrees else 1
        self._turning = (T_meas, count)
        if count >= self.params.flip_confirm:
            # Really turned: take the observed orientation, as uncertain as a first observation.
            self._turning = None
            R, P = T_meas[:3, :3].copy(), P.copy()
            P[3:, :] = 0.
            P[:, 3:] = 0.
            P[3:, 3:] = np.eye(3) * rotation_variance
            axis = None if self.symmetry_axis is None else R @ self.symmetry_axis
        # The orientation is held until confirmed (or was just replaced); the position follows.
        return _correct(c, R, P, c_z, T_meas[:3, :3], Rm, axis, position_only=True)


class TrackManager:
    """Tracks of all parts (see the module docstring); call step() once per detections frame."""

    def __init__(self, params=None):
        self.params = params or KalmanParams()
        self.tracks = {}                 # id -> PoseTrack, in creation order
        self._sources = {}               # last detector id of each live track -> track id (used by find)
        self._next = 0                   # global track counter, never reused (not even after clear())
        self._last = None                # stamp of the last step (s)

    def held(self):
        """The track in the gripper, or None."""
        return next((t for t in self.tracks.values() if t.mode == 'held'), None)

    def clear(self):
        """Forget every track (their numbers are not reused)."""
        self.tracks.clear()
        self._sources.clear()
        self._last = None

    def add(self, detection, now):
        """Create a track from one detection, with id f'{id_prefix}_t{n}'.

        id_prefix is the detector id up to its last '_'. Also used for a held pseudo-track created
        from a pose only, e.g. Detection(target_id, '', T_W_O) with an unknown class.
        """
        source = detection.source_id or ''
        prefix = source.rsplit('_', 1)[0] if '_' in source else source
        track = PoseTrack(f'{prefix or detection.class_id.lower() or "part"}_t{self._next}', detection, now,
                          self.params)
        self._next += 1
        self.tracks[track.id] = track
        if source:
            self._sources[source] = track.id
        return track

    def step(self, detections, now):
        """Process one detections frame stamped now (s); returns all live tracks.

        Drops expired tracks, predicts, associates per class, updates or creates tracks, and
        counts misses for the others; .updated marks tracks matched or created by this frame.
        A stamp more than clock_back_s in the past (log replay loop) first forgets the resting
        tracks; a smaller step back is a frame out of order and is used without prediction, and
        the clock does not go back.

        Held tracks are driven by the caller (predict / update_held) and are never predicted,
        updated or dropped here. A detection of their class at their last world pose (call
        world_pose() with the camera pose of this frame first) is the held part seen by the
        detector and starts no new track.
        """
        now = float(now)
        p = self.params
        loop = self._last is not None and now < self._last - p.clock_back_s
        dt = 0. if self._last is None or loop else max(now - self._last, 0.)
        self._last = now if self._last is None or loop else max(self._last, now)
        expired = [i for i, t in self.tracks.items()
                   if t.mode == 'resting' and (loop or now - t.last_seen > p.track_timeout_s)]
        for track_id in expired:
            del self.tracks[track_id]
        if expired:
            self._sources = {s: i for s, i in self._sources.items() if i in self.tracks}
        resting = [t for t in self.tracks.values() if t.mode == 'resting']
        for track in self.tracks.values():
            track.updated = False
        for track in resting:
            track.predict(dt)
        by_class = {}
        for detection in detections:
            by_class.setdefault(detection.class_id, []).append(detection)
        for class_id, group in by_class.items():
            candidates = [t for t in self.tracks.values() if t.class_id == class_id]
            taken = set()
            for track, j in self._associate(candidates, group):
                taken.add(j)
                if track.mode == 'resting':
                    self._hit(track, group[j], now)
            for j, detection in enumerate(group):
                if j not in taken:
                    self.add(detection, now)
        for track in resting:
            if not track.updated:
                track.misses += 1       # coasting: predicted only
        return list(self.tracks.values())

    def find(self, source_id=None, pose=None, radius=.05, class_id=None):
        """Track of a detector or track id (id map first), else the one nearest to pose.

        pose is a 4 x 4 world pose of the part (its model centre is compared) or a world point;
        only tracks within radius (m) qualify and class_id restricts both searches. Returns None
        when nothing matches.
        """
        def allowed(track):
            return track is not None and (class_id is None or track.class_id == class_id)
        if source_id:
            track = self.tracks.get(source_id) or self.tracks.get(self._sources.get(source_id))
            if allowed(track):
                return track
        if pose is None:
            return None
        pose = np.asarray(pose, float)
        best, best_distance = None, radius
        for track in self.tracks.values():
            if allowed(track):
                point = _centre(pose, track.centre) if pose.shape == (4, 4) else pose.reshape(3)
                distance = np.linalg.norm(track.c - point)
                if distance <= best_distance:
                    best, best_distance = track, distance
        return best

    def _hit(self, track, detection, now):
        """Resting update of a track matched to a detection."""
        track.update(detection.pose)
        track.hits += 1
        track.misses = 0
        track.last_seen = max(track.last_seen, now)     # a frame out of order does not shorten its life
        track.updated = True
        track.confirmed = track.hits >= self.params.min_hits
        if self._sources.get(track.source_id) == track.id:
            del self._sources[track.source_id]    # one detector id per track keeps the map bounded
        track.source_id = detection.source_id
        track.detection = _summary(detection)
        if detection.source_id:
            self._sources[detection.source_id] = track.id

    @staticmethod
    def _associate(tracks, detections):
        """Hungarian assignment on |dc| / r + 0.15 angle / pi over gated pairs; returns [(track, detection index)]."""
        if not tracks or not detections:
            return []
        measured = np.array([_centre(d.pose, d.bbox_center) for d in detections])
        radius = np.array([t.gate_radius() for t in tracks])
        distance = np.linalg.norm(np.array([t.c for t in tracks])[:, None] - measured[None], axis=2)
        costs = np.full(distance.shape, 1e6)
        for i, j in zip(*np.nonzero(distance <= radius[:, None])):
            track = tracks[i]
            angle = pose_difference(track.pose(), detections[j].pose, track.centre, track.symmetry_axis)[1]
            costs[i, j] = distance[i, j] / radius[i] + .15 * angle / np.pi
        rows, cols = linear_sum_assignment(costs)
        return [(tracks[i], j) for i, j in zip(rows, cols) if costs[i, j] < 1e6]
