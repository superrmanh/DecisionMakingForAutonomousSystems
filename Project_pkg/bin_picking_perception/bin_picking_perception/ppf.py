"""Point Pair Feature voting (Drost et al., CVPR 2010) with symmetry-aware pose clustering.

For two oriented points (m1, n1), (m2, n2) with d = m2 - m1, the feature
F = (|d|, angle(n1, d), angle(n2, d), angle(n1, n2)) does not depend on the object pose.
Model pairs are hashed by quantised F. Each scene reference point votes for
(model reference point, alpha); every vote peak defines a full pose.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from . import native
from .camera import rotation_about


def align_to_x(points, normals):
    """Per-point rotations R with R @ n = +x, as an N x 3 x 3 array."""
    normals = normals / np.linalg.norm(normals, axis=1, keepdims=True)
    x = np.array([1., 0., 0.])
    axis = np.cross(normals, x)
    sine = np.linalg.norm(axis, axis=1)
    cosine = normals @ x
    result = np.empty((len(normals), 3, 3))
    regular = sine > 1e-9
    axis[regular] /= sine[regular, None]
    k = np.zeros((len(normals), 3, 3))
    k[:, 0, 1], k[:, 0, 2] = -axis[:, 2], axis[:, 1]
    k[:, 1, 0], k[:, 1, 2] = axis[:, 2], -axis[:, 0]
    k[:, 2, 0], k[:, 2, 1] = -axis[:, 1], axis[:, 0]
    angle = np.arctan2(sine, cosine)
    result[:] = (np.eye(3) + np.sin(angle)[:, None, None] * k
                 + (1 - np.cos(angle))[:, None, None] * k @ k)
    flipped = ~regular & (cosine < 0)
    result[flipped] = rotation_about([0., 0., 1.], np.pi)
    result[~regular & (cosine >= 0)] = np.eye(3)
    return result


def pair_features(p1, n1, p2, n2):
    """Point pair feature (distance, angle(n1, d), angle(n2, d), angle(n1, n2)) of point pairs."""
    d = p2 - p1
    distance = np.linalg.norm(d, axis=-1)
    unit = d / np.maximum(distance, 1e-12)[..., None]

    def angle(a, b):
        return np.arccos(np.clip(np.einsum('...d,...d->...', a, b), -1, 1))

    return distance, angle(n1, unit), angle(n2, unit), angle(n1, n2)


def pair_alpha(rotations, p1, p2):
    """Angle of p2 about +x after moving p1 to the origin and its normal n1 onto +x."""
    local = np.einsum('nij,nj->ni', rotations, p2 - p1)
    return np.arctan2(local[:, 2], local[:, 1])


@dataclass
class PoseHypothesis:
    """Pose candidate from PPF voting or clustering."""
    pose: np.ndarray   # 4 x 4 model -> scene (optical frame)
    votes: float


class PPFModel:
    """Hash table of all model point pairs, quantised by distance_step (metres) and angle_step (rad)."""
    def __init__(self, points, normals, distance_step, angle_step=np.deg2rad(12),
                 alpha_bins=30, symmetry_axis=None):
        self.points = np.asarray(points, float)
        self.normals = np.asarray(normals, float)
        self.distance_step = distance_step
        self.angle_step = angle_step
        self.alpha_bins = alpha_bins
        self.symmetry_axis = symmetry_axis
        self.max_distance = float(np.max(np.linalg.norm(
            self.points[:, None] - self.points[None], axis=-1))) if len(points) < 4000 else None
        if self.max_distance is None:
            extent = self.points.max(axis=0) - self.points.min(axis=0)
            self.max_distance = float(np.linalg.norm(extent))
        self.rotations = align_to_x(self.points, self.normals)
        n = len(self.points)
        first, second = np.nonzero(~np.eye(n, dtype=bool))
        keys = self.keys(*pair_features(self.points[first], self.normals[first],
                                         self.points[second], self.normals[second]))
        alpha = pair_alpha(self.rotations[first], self.points[first], self.points[second])
        order = np.argsort(keys, kind='stable')
        self.table_keys = keys[order]
        self.table_reference = first[order]
        self.table_alpha = alpha[order]

    def keys(self, distance, a1, a2, a3):
        """Integer hash key of quantised pair features."""
        bins = int(np.ceil(np.pi / self.angle_step)) + 1
        q = [np.floor(distance / self.distance_step).astype(np.int64)]
        q += [np.floor(a / self.angle_step).astype(np.int64) for a in (a1, a2, a3)]
        return ((q[0] * bins + q[1]) * bins + q[2]) * bins + q[3]

    def vote(self, scene_points, scene_normals, reference_step=5, peaks_per_reference=3,
             max_pairs_per_reference=None, seed=0):
        """Raw pose hypotheses, up to peaks_per_reference per scene reference point.

        Every reference_step-th scene point is a reference; max_pairs_per_reference randomly limits
        its partner points. Returns a list of PoseHypothesis.
        """
        scene_points = np.asarray(scene_points, float)
        scene_normals = np.asarray(scene_normals, float)
        if len(scene_points) < 3:
            return []
        if native.LIB is not None:
            # Same voting in the native kernel; its pair sampling uses its own random generator.
            poses, votes = native.ppf_vote(self, scene_points, scene_normals, reference_step,
                                           peaks_per_reference, max_pairs_per_reference, seed)
            return [PoseHypothesis(pose, float(v)) for pose, v in zip(poses, votes)]
        tree = cKDTree(scene_points)
        references = np.arange(0, len(scene_points), max(1, reference_step))
        rotations = align_to_x(scene_points[references], scene_normals[references])
        neighbours = tree.query_ball_point(scene_points[references], self.max_distance)
        random = np.random.default_rng(seed)
        hypotheses = []
        n_model = len(self.points)
        width = 2 * np.pi / self.alpha_bins
        for slot, (reference, others) in enumerate(zip(references, neighbours)):
            others = np.asarray(others, dtype=np.int64)
            others = others[others != reference]
            if len(others) == 0:
                continue
            if max_pairs_per_reference and len(others) > max_pairs_per_reference:
                others = random.choice(others, max_pairs_per_reference, replace=False)
            s1, n1 = scene_points[reference], scene_normals[reference]
            keys = self.keys(*pair_features(s1[None], n1[None], scene_points[others],
                                            scene_normals[others]))
            # pair_alpha with this reference's single rotation, without repeating it per pair
            local = (scene_points[others] - s1) @ rotations[slot].T
            alpha_scene = np.arctan2(local[:, 2], local[:, 1])
            start = np.searchsorted(self.table_keys, keys, 'left')
            stop = np.searchsorted(self.table_keys, keys, 'right')
            lengths = stop - start
            total = int(lengths.sum())
            if total == 0:
                continue
            owner = np.repeat(np.arange(len(keys)), lengths)
            entry = np.repeat(start - np.cumsum(lengths) + lengths, lengths) + np.arange(total)
            alpha = alpha_scene[owner] - self.table_alpha[entry]
            alpha_bin = np.floor(np.mod(alpha + np.pi, 2 * np.pi) / width).astype(np.int64) % self.alpha_bins
            accumulator = np.bincount(self.table_reference[entry] * self.alpha_bins + alpha_bin,
                                      minlength=n_model * self.alpha_bins)
            # Only the few highest bins are needed: partition instead of sorting all of them,
            # keeping the order of a full descending sort (ties: highest index first).
            count = min(peaks_per_reference, len(accumulator))
            threshold = np.partition(accumulator, -count)[-count]
            candidates = np.nonzero(accumulator >= threshold)[0]
            best = candidates[np.lexsort((-candidates, -accumulator[candidates]))][:count]
            top = accumulator[best[0]]
            for flat in best:
                votes = accumulator[flat]
                if votes < .9 * top or votes == 0:
                    break
                model_index, a_bin = divmod(int(flat), self.alpha_bins)
                angle = (a_bin + .5) * width - np.pi
                # scene <- model: Ts^-1 Rx(alpha) Tm, where T moves the point to the origin and its
                # normal onto +x.
                rm = self.rotations[model_index]
                rs = rotations[slot]
                rotation = rs.T @ rotation_about([1., 0., 0.], angle) @ rm
                translation = s1 - rotation @ self.points[model_index]
                pose = np.eye(4)
                pose[:3, :3], pose[:3, 3] = rotation, translation
                hypotheses.append(PoseHypothesis(pose, float(votes)))
        return hypotheses


def pose_difference(a, b, centre, symmetry_axis=None):
    """Distance (metres) between the posed model centres and rotation angle (rad) between two poses.

    With an axis of symmetry only the direction of that axis is compared.
    """
    ca = a[:3, :3] @ centre + a[:3, 3]
    cb = b[:3, :3] @ centre + b[:3, 3]
    translation = float(np.linalg.norm(ca - cb))
    if symmetry_axis is not None:
        cosine = (a[:3, :3] @ symmetry_axis) @ (b[:3, :3] @ symmetry_axis)
    else:
        cosine = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
    return translation, float(np.arccos(np.clip(cosine, -1, 1)))


def cluster_poses(hypotheses, centre, translation_limit, angle_limit, symmetry_axis=None,
                  max_clusters=10):
    """Greedy clustering around the strongest remaining pose; summed votes rank the clusters.

    Vectorised over hypotheses: one pass per seed, at most 3 * max_clusters seeds. Returns up
    to max_clusters PoseHypothesis (seed pose, summed votes).
    """
    if not hypotheses:
        return []
    order = np.argsort([-h.votes for h in hypotheses], kind='stable')
    poses = np.stack([hypotheses[i].pose for i in order])
    votes = np.array([hypotheses[i].votes for i in order])
    centres = np.einsum('nij,j->ni', poses[:, :3, :3], centre) + poses[:, :3, 3]
    if symmetry_axis is not None:
        axes = np.einsum('nij,j->ni', poses[:, :3, :3], symmetry_axis)
    remaining = np.ones(len(poses), dtype=bool)
    clusters = []
    cosine_limit = np.cos(angle_limit)
    while remaining.any() and len(clusters) < 3 * max_clusters:
        seed = int(np.argmax(remaining))
        close = np.linalg.norm(centres - centres[seed], axis=1) < translation_limit
        if symmetry_axis is not None:
            close &= axes @ axes[seed] > cosine_limit
        else:
            traces = np.einsum('nij,ij->n', poses[:, :3, :3], poses[seed, :3, :3])
            close &= (traces - 1) / 2 > cosine_limit
        members = close & remaining
        members[seed] = True
        clusters.append((seed, float(votes[members].sum())))
        remaining &= ~members
    clusters.sort(key=lambda c: -c[1])
    return [PoseHypothesis(poses[seed].copy(), total) for seed, total in clusters[:max_clusters]]
