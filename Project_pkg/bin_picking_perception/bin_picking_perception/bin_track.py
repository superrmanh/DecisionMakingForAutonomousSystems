"""The bin as one filtered track (no ROS dependencies).

A measurement is the bin reported by box_boundary.world_box: the 'bin_bottom' entry's pose
(origin on the floor at the centre of the bottom contour, x / y along the bin sides, z up)
with the bottom contour (z from 0 to the rim), the 'bin_top' entry's top contour, and the
side states encoded in the name 'bin/<sides>' (order x-, x+, y-, y+; 'M' measured wall,
'H' held wall, '-' only the floor seen there).

Confirmation: early readings are the least stable (wrong size or bin type, shifted pose), so
the bin is confirmed only after confirm_frames consecutive consistent measurements. A
consistent measurement is complete (every side a wall, M or H; with a '-' side neither the
centre nor the size is the bin's), has a size that fits the most probable known bin (inner
floor equal to the bottom contour within model_gate * model_sigma), lies within gate_m /
gate_deg of the bin filtered so far, and that bin type is at least min_box_confidence
probable. An inconsistent frame before confirmation restarts the run from itself.
- Type belief: per known bin (box_boundary.BIN_MODELS or configured models) a log-likelihood
  summed over the complete measurements with forgetting (model_memory per frame). The type is
  the most probable one at confirmation. It changes only when another type is at least
  min_box_confidence probable and fits the measurement better for type_switch_frames
  consecutive measurements (hysteresis); the filter then restarts its pose and size from
  that measurement.
- Box confidence: the probability of the bin's type (confidence(); before confirmation, that
  of the most probable type). The tracker never confirms a type, nor switches to one, below
  min_box_confidence. A confirmed bin stays confirmed and keeps its type when the belief
  drops (no flicker). Range 0..1; 0 confirms on consistent frames alone.
- Symmetry: the bin looks the same turned by 180 deg about its z (and its frame may come with
  x and y swapped), so each measurement is first turned by the quarter turn about its z that
  brings it closest to the state (extents and side states follow); x and y never swap.
- Pose: an error-state Kalman filter (kalman._correct, constant pose) on the bottom pose; the
  extents (bottom and top contours, rim) are low-gain filtered (size_gain) in the filtered
  bin's frame. A confirmed bin ignores a single measurement elsewhere (beyond the gates) or
  of a size no known bin has; relocate_frames consecutive mutually agreeing measurements
  elsewhere move it there. Once a complete measurement was taken, a measurement with an
  unseen side changes nothing (before that the track is simply the newest measurement).
"""
from dataclasses import dataclass, fields
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .box_boundary import BIN_MODELS
from .camera import pose_from_msg
from .kalman import _correct, _diag

# BinParams fields that must be integers.
_INTEGERS = ('bin_confirm_frames', 'bin_relocate_frames', 'bin_type_switch_frames')
_QUARTER = np.array([[0., -1., 0., 0.], [1., 0., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]])   # Rz(90 deg)
MIN_LIKELIHOOD = 1e-3     # likelihood floor for a measurement that no bin of a type can produce


@dataclass
class BinParams:
    """Filter, consistency gates, confirmation and type belief of the bin.

    Sigmas are in metres and radians unless the name says deg; process noises q_* are per
    sqrt(s). Flat names, suitable as ROS parameters. Values are nominal and should be tuned.
    """
    bin_q_pos: float = .0005               # process noise (the bin is not moved during a run)
    bin_q_rot: float = np.deg2rad(.1)
    bin_r_pos: float = .005                # measurement noise (centre of the bottom contour)
    bin_r_rot: float = np.deg2rad(1.)
    bin_size_gain: float = .2              # low-pass gain of the extents
    bin_gate_m: float = .03                # consistent: every wall and the floor within this distance of the bin ...
    bin_gate_deg: float = 5.               # ... and turned less than this
    bin_confirm_frames: int = 8            # consistent complete measurements in a row before the bin is confirmed ...
    # ... with its type at least this probable; also the probability another type needs to
    # replace it
    min_box_confidence: float = .9
    bin_relocate_frames: int = 6           # agreeing measurements elsewhere in a row that move a confirmed bin
    bin_model_sigma: float = .015          # spread of a measured floor side about the bin model's (metres)
    bin_model_gate: float = 3.             # a side more than this many sigmas off cannot be that bin
    bin_model_memory: float = .95          # type evidence kept per measurement (forgetting factor)
    bin_type_switch_frames: int = 10       # measurements in a row in which another type must dominate to replace the type
    bin_timeout_s: float = 60.             # the track is dropped when unseen this long (s)

    def __post_init__(self):
        """Validate ranges: all values finite and > 0 (min_box_confidence may be 0), gains <= 1."""
        for f in fields(self):
            value = getattr(self, f.name)
            if not np.isfinite(value) or value < 0 or (value == 0 and f.name != 'min_box_confidence'):
                raise ValueError(f'{f.name} must be finite and > 0, got {value!r}')
        if (self.bin_size_gain > 1 or self.min_box_confidence > 1 or self.bin_model_memory > 1 or
                self.bin_gate_deg >= 45):
            raise ValueError('bin_size_gain, bin_model_memory <= 1, min_box_confidence in 0..1, bin_gate_deg < 45')
        if min(self.bin_confirm_frames, self.bin_relocate_frames, self.bin_type_switch_frames) < 1:
            raise ValueError('bin_confirm_frames, bin_relocate_frames and bin_type_switch_frames must be >= 1')

    @classmethod
    def from_mapping(cls, m):
        """Build from flat keys (ROS parameters, YAML); missing keys keep defaults, unknown keys raise ValueError."""
        unknown = sorted(set(m) - {f.name for f in fields(cls)})
        if unknown:
            raise ValueError(f'unknown bin parameters: {unknown}')
        values = {}
        for key, value in m.items():
            if isinstance(value, bool):          # booleans are rejected (float(True) would be 1)
                raise ValueError(f'{key} must be a number, got {value!r}')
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


def bin_models(names=None, sizes=None):
    """Known bins as box_boundary.BIN_MODELS-style dicts (name, rim, floor, depth, outer; metres).

    names / sizes: per name 7 values (rim short, long, inner floor short, long, depth, outer
    short, long). Both None: a copy of BIN_MODELS.
    """
    if names is None and sizes is None:
        return [dict(model) for model in BIN_MODELS]
    names, sizes = list(names or ()), [float(v) for v in sizes or ()]
    if not names or len(sizes) != 7 * len(names):
        raise ValueError(f'bin models need 7 sizes per name, got {len(names)} names and {len(sizes)} sizes')
    return [dict(name=str(name), rim=tuple(sorted(sizes[7 * i:7 * i + 2])),
                 floor=tuple(sorted(sizes[7 * i + 2:7 * i + 4])), depth=sizes[7 * i + 4],
                 outer=tuple(sorted(sizes[7 * i + 5:7 * i + 7]))) for i, name in enumerate(names)]


def _bounds(low, high):
    """2 x 3 [min, max] array from two geometry_msgs/Point-like objects."""
    return np.array([[low.x, low.y, low.z], [high.x, high.y, high.z]], float)


def _turn_bounds(bounds):
    """[local_min, local_max] expressed in the frame turned by Rz(90 deg): x' = y, y' = -x."""
    (x0, y0, z0), (x1, y1, z1) = bounds
    return np.array([[y0, -x1, z0], [y1, -x0, z1]])


@dataclass
class BinMeasurement:
    """One bin measurement (see the module docstring).

    pose: 4 x 4 bottom pose in the world; bottom / top: [local_min, local_max] contours in that
    frame (top None when missing); sides: 4 characters for x-, x+, y-, y+, each M / H / -.
    """
    pose: np.ndarray
    bottom: np.ndarray
    top: np.ndarray = None
    sides: str = '----'

    def __post_init__(self):
        self.pose = np.asarray(self.pose, float)
        self.bottom = np.asarray(self.bottom, float).reshape(2, 3)
        self.top = None if self.top is None else np.asarray(self.top, float).reshape(2, 3)
        sides = str(self.sides or '')
        self.sides = sides if len(sides) == 4 and set(sides) <= set('MH-') else '----'

    @property
    def complete(self):
        """True when every side is a wall (measured or held): centre and size are the bin's."""
        return '-' not in self.sides

    @classmethod
    def from_entries(cls, entries):
        """Build from scene pose entries (objects with name, category, pose, local_min, local_max).

        Uses the 'bin_bottom' and 'bin_top' categories; returns None without a finite 'bin_bottom'.
        """
        entries = list(entries)
        bottom = next((e for e in entries if e.category == 'bin_bottom'), None)
        top = next((e for e in entries if e.category == 'bin_top'), None)
        if bottom is None:
            return None
        try:
            pose = pose_from_msg(bottom.pose)
        except ValueError:
            return None
        low_high = _bounds(bottom.local_min, bottom.local_max)
        top_bounds = None if top is None else _bounds(top.local_min, top.local_max)
        if not (np.isfinite(pose).all() and np.isfinite(low_high).all()):
            return None
        if top_bounds is not None and not np.isfinite(top_bounds).all():
            top_bounds = None
        name = str(bottom.name)
        return cls(pose, low_high, top_bounds, name.split('/', 1)[1] if '/' in name else '')

    def turned(self, quarter_turns):
        """The same bin in its frame turned by quarter_turns x 90 deg about z (extents and sides follow)."""
        result = self
        for _ in range(int(quarter_turns) % 4):
            s = result.sides
            result = BinMeasurement(result.pose @ _QUARTER, _turn_bounds(result.bottom),
                                    None if result.top is None else _turn_bounds(result.top), s[2] + s[3] + s[1] + s[0])
        return result

    def likelihoods(self, models, sigma, gate):
        """Per known bin: exp(-chi2 / 2) of the bottom contour sides against its inner floor.

        The better of the two side orderings is used; 0 when a side is more than gate sigmas off.
        Returns None for an incomplete measurement (no size).
        """
        if not self.complete:
            return None
        size = self.bottom[1, :2] - self.bottom[0, :2]
        result = np.zeros(len(models))
        for k, model in enumerate(models):
            for order in ((0, 1), (1, 0)):
                errors = (size - np.asarray(model['floor'], float)[list(order)]) / sigma
                if np.all(np.abs(errors) <= gate):
                    result[k] = max(result[k], math.exp(-.5 * float(errors @ errors)))
        return result


def _angle_deg(R_a, R_b):
    """Rotation angle (deg) between two rotation matrices."""
    return float(np.degrees(np.linalg.norm(Rotation.from_matrix(R_a.T @ R_b).as_rotvec())))


def _difference(T_a, bottom_a, T_b, bottom_b):
    """(largest wall / floor shift in m, rotation in deg) of bin b relative to bin a, in a's frame."""
    relative = np.linalg.inv(T_a) @ T_b
    walls = bottom_b + relative[:3, 3]
    shift = max(float(np.abs(walls[:, :2] - bottom_a[:, :2]).max()), abs(float(relative[2, 3])))
    return shift, _angle_deg(T_a[:3, :3], T_b[:3, :3])


class BinTrack:
    """Filtered bin track (see the module docstring).

    update() returns what a measurement did: 'started' | 'replaced' (no complete measurement
    yet: the newest is taken as is) | 'run' (consistent, before confirmation) | 'restarted'
    (inconsistent before confirmation: the run starts again from it) | 'fused' | 'partial' (a
    side not seen: ignored) | 'misfit' (no known bin has its size: ignored) | 'elsewhere'
    (beyond the gates: ignored) | 'moved' (relocated) | 'switched' (type changed: restarted
    there). events lists what the last update decided: ('confirmed', type),
    ('type', from, to), ('moved',).
    """

    def __init__(self, track_id, measurement, now, params=None, models=None):
        self.id, self.class_id = track_id, 'Bin'
        self.params = params or BinParams()
        self.models = models or bin_models()
        self.evidence = np.zeros(len(self.models))   # discounted log-likelihood of each known bin
        self.frames = 0                                # complete measurements that contributed evidence
        self.type = None                               # index of the bin type (set at confirmation)
        self.confirmed = False
        self.run = 0                                   # consistent complete measurements in a row (before confirmation)
        self.hits, self.moves, self.switches = 0, 0, 0
        self.first_seen = self.last_seen = self.last_stamp = float(now)
        self.c = self.R = self.P = self.bottom = self.top = None
        self.sides, self.complete = '----', False
        self.events = []
        self._contrary = (None, 0)                     # (type dominating the current one, measurements in a row)
        self._elsewhere = (None, 0)                    # (last measurement elsewhere, measurements in a row)
        self.update(measurement, now)

    def pose(self):
        """4 x 4 filtered bottom pose of the bin in the world frame."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.R, self.c
        return T

    def probabilities(self):
        """Normalised probability of each known bin type."""
        weights = np.exp(self.evidence - self.evidence.max())
        return weights / weights.sum()

    def belief(self):
        """{type name: probability}."""
        return {model['name']: float(p) for model, p in zip(self.models, self.probabilities())}

    def type_name(self):
        """Name of the confirmed bin type, or None."""
        return None if self.type is None else self.models[self.type]['name']

    def confidence(self):
        """Box confidence: probability of the bin's type (before confirmation, of the most probable type).

        0 without any complete measurement.
        """
        if self.type is None and not self.frames:
            return 0.
        probabilities = self.probabilities()
        return float(probabilities[self.type if self.type is not None else int(np.argmax(probabilities))])

    def sigma_m(self):
        """Position sigma (m) along the most uncertain direction."""
        return float(np.sqrt(np.linalg.eigvalsh(self.P[:3, :3])[-1]))

    def sigma_deg(self):
        """Rotation sigma (deg) about the most uncertain axis."""
        return float(np.degrees(np.sqrt(np.linalg.eigvalsh(self.P[3:, 3:])[-1])))

    def predict(self, dt):
        """Constant-pose prediction: the covariance grows by q^2 dt."""
        p = self.params
        self.P = self.P + _diag(p.bin_q_pos, p.bin_q_rot) * max(float(dt), 0.)

    def update(self, measurement, now):
        """Process one BinMeasurement stamped now (s); returns the outcome string (see class docstring)."""
        p, now = self.params, float(now)
        self.events = []
        if self.c is not None:
            self.predict(now - self.last_stamp)       # a frame out of order gets no prediction
            measurement = measurement.turned(self._quarter_turns(measurement))
        self.last_stamp, self.last_seen = max(self.last_stamp, now), max(self.last_seen, now)
        self.hits += 1
        likelihoods = measurement.likelihoods(self.models, p.bin_model_sigma, p.bin_model_gate)
        switched = likelihoods is not None and self._evidence(likelihoods)
        if self.c is None:
            self._start(measurement)
            self.run = int(self._fits(likelihoods))
            return self._confirm('started')
        if not measurement.complete:
            if self.complete:
                return 'partial'
            self._start(measurement)
            return 'replaced'
        if switched:                                  # its size matches the new type: the filter restarts there
            self._start(measurement)
            self._elsewhere = (None, 0)
            return 'switched'
        near = self.complete and self._near(self.pose(), self.bottom, measurement)
        if not self.confirmed:
            if near and self._fits(likelihoods):
                self._fuse(measurement)
                self.run += 1
                return self._confirm('run')
            self._start(measurement)
            self.run = int(self._fits(likelihoods))
            return self._confirm('restarted')
        if not likelihoods.any():
            return 'misfit'
        if near:
            self._fuse(measurement)
            self._elsewhere = (None, 0)
            return 'fused'
        seen, count = self._elsewhere
        count = count + 1 if seen is not None and self._near(seen.pose, seen.bottom, measurement) else 1
        self._elsewhere = (measurement, count)
        if count < p.bin_relocate_frames:
            return 'elsewhere'
        self._start(measurement)
        self._elsewhere = (None, 0)
        self.moves += 1
        self.events.append(('moved',))
        return 'moved'

    def _quarter_turns(self, measurement):
        """Quarter turn about its z that brings the measurement closest to the state orientation."""
        return min(range(4), key=lambda k: _angle_deg(self.R, (measurement.pose @ np.linalg.matrix_power(
            _QUARTER, k))[:3, :3]))

    def _evidence(self, likelihoods):
        """Add the evidence of a complete measurement; True when the type switched (hysteresis)."""
        p = self.params
        self.evidence = p.bin_model_memory * self.evidence + np.log(np.maximum(likelihoods, MIN_LIKELIHOOD))
        self.frames += 1
        if self.type is None:
            return False
        probabilities = self.probabilities()
        best = int(np.argmax(probabilities))
        # Contrary: another type dominates the belief AND this measurement fits it better (the belief
        # lags behind the measurements, so a run of them back to the current type is no evidence for
        # the other one).
        if (best == self.type or probabilities[best] < p.min_box_confidence or
                likelihoods[best] <= likelihoods[self.type]):
            self._contrary = (None, 0)
            return False
        other, count = self._contrary
        count = count + 1 if other == best else 1
        self._contrary = (best, count)
        if count < p.bin_type_switch_frames:
            return False
        self.events.append(('type', self.type_name(), self.models[best]['name']))
        self.type, self._contrary = best, (None, 0)
        self.switches += 1
        return True

    def _fits(self, likelihoods):
        """True for a complete measurement whose size the most probable known bin can have."""
        return likelihoods is not None and likelihoods[int(np.argmax(self.probabilities()))] > 0

    def _confirm(self, result):
        """Confirm the bin when the run is long enough and the type probable enough; returns result."""
        p = self.params
        best = int(np.argmax(self.probabilities()))
        if (not self.confirmed and self.run >= p.bin_confirm_frames and
                self.probabilities()[best] >= p.min_box_confidence):
            self.confirmed, self.type = True, best
            self.events.append(('confirmed', self.type_name()))
        return result

    def _near(self, T, bottom, measurement):
        """True when the measurement lies within the position and angle gates of (T, bottom)."""
        shift, turn = _difference(T, bottom, measurement.pose, measurement.bottom)
        return shift <= self.params.bin_gate_m and turn <= self.params.bin_gate_deg

    def _start(self, measurement):
        """Reset the filter to the measurement."""
        p = self.params
        self.R, self.c = measurement.pose[:3, :3].copy(), measurement.pose[:3, 3].copy()
        self.P = _diag(p.bin_r_pos, p.bin_r_rot)
        self.bottom = measurement.bottom.copy()
        self.top = None if measurement.top is None else measurement.top.copy()
        self.sides, self.complete = measurement.sides, measurement.complete

    def _fuse(self, measurement):
        """Kalman update of the pose, then low-gain update of the extents in the filtered frame."""
        p = self.params
        self.c, self.R, self.P = _correct(self.c, self.R, self.P, measurement.pose[:3, 3], measurement.pose[:3, :3],
                                          _diag(p.bin_r_pos, p.bin_r_rot))
        offset = (np.linalg.inv(self.pose()) @ measurement.pose)[:3, 3]
        self.bottom = self.bottom + p.bin_size_gain * (measurement.bottom + offset - self.bottom)
        if measurement.top is not None:
            top = measurement.top + offset
            self.top = top if self.top is None else self.top + p.bin_size_gain * (top - self.top)
        self.sides = measurement.sides
