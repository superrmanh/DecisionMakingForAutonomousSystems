"""Detector: scene cloud -> per-cluster PPF hypotheses -> batched ICP -> verification -> class competition.

TemplateDetector finds one object class; MultiDetector shares one scene cloud between several
classes (one worker process per class when parallel) and gives each scene point to at most one
detection, so the class that explains a surface best is the one reported. Main properties:

- Support planes are validated (cloud.support_planes): coplanar tops of a pile are not a floor.
- Every cluster gets ppf_hypotheses_per_cluster hypotheses; max_hypotheses_total only bounds
  extreme scenes.
- All hypotheses are refined in one batch, on the GPU when available (native.BATCH_LIB).
- Fitness ignores model points hidden by other parts (seen in front of them in the depth
  image): in a pile a correct pose is often half covered by its neighbours.
- Acceptance distances grow with the measured depth noise of the frame, up to a bound.
- Two accepted parts cannot interpenetrate: a duplicate shifted along a symmetry axis shares
  most of its surface with the original, two touching parts very little of it.
- A conservative dense refinement runs per class, in the worker, as one batch.
- Clusters already explained by tracked parts are not searched again.
- The per-class worker processes start concurrently.

Optional checks for full bins (each off unless a class enables it, or on where DEFAULTS say so):

- min_inliers_floor: min_inliers counts the points of a whole, unhidden part at
  inlier_reference_z. A part partly covered by neighbours, or farther away (fewer pixels per
  mm^2), cannot show that many; the requirement shrinks with the part's unhidden fraction and
  its expected point density, down to min_inliers_floor.
- axis_max_elevation_deg: a part with a symmetry axis lies with that axis near the bin floor;
  it may lean on others but never stands on end. Hypotheses (with axis_hypothesis_slack_deg)
  and refined poses steeper than that above the floor are dropped. The floor is the bin floor
  from box_boundary, else the largest removed plane; with neither the check is off.
- region_split: in a full bin a cluster can hold tens of touching parts, and
  ppf_hypotheses_per_cluster for the whole cluster would leave most parts without a hypothesis.
  A cluster larger than region_split_factor visible parts is split into part-sized regions from
  the top down (centres taken highest first above the bin floor, at most region_max per
  cluster): the cluster votes once, each hypothesis goes to the region nearest its part centre,
  and each region keeps region_hypotheses of its own, so the parts on top come first. Only
  inside a found bin; elsewhere large clusters are tables or other bins.
- boundary_voxel: boundary_continuity draws the silhouette from projected model points. With a
  coarse ICP sampling the points of a part close to the camera are several pixels apart and
  the silhouette has holes; it is therefore drawn from a model sampled this finely.
- max_on_wall: a fit whose matched points lie mostly (more than this fraction) within
  on_wall_distance of a bin wall (a large steep plane, box_boundary.wall_candidates, or a wall
  of the found bin) is a model laid on the wall face, not a part.
- support_from_box, box_from_walls: the bin is also found from its walls when the floor is
  hidden, and inside a found bin the bin floor is the support.
- max_on_support: a fit whose matched scene points lie mostly on a support (within
  on_support_distance of a support plane or of the bin floor) is a flat model face laid on the
  floor, not a part. In full bins the floor is often not removed as a plane (it is not a
  validated support), so its points stay in the cloud.
- edge_reference_fraction: mostly flat parts fit at many poses on any flat patch. This
  fraction of the PPF reference points is taken where the surface folds (high normal
  variation within edge_radius); the rest are spread uniformly.

Fits into the bin walls: when a thin strip of wall face remains in the cloud, a flat model face
can lie on it with most of the body behind the wall; the depth check counts such points as
occluded and the occlusion-aware fitness rises to 1. These checks reject such fits:

- max_outside_box: a fit with more than this fraction of its model points more than
  outside_box_tolerance beyond the bin walls is not in the bin. Only used with the bin held to
  a known size (box_boundary.BoxTracker, boundary.known); the floor is not used, as on real
  depth it lies a few mm above the bottom of the parts on it.
- max_buried: a fit whose visible model points lie, for more than this fraction, more than
  buried_behind behind a wall or rim surface that its matched points lie on (up to two planes
  holding at least buried_min_plane of them, within buried_distance of the plane) is pushed
  into the wall. Only measured depth is used (before the bin mask), so the check holds when
  the found bin is slightly off or a side is not seen. Points the part hides itself are left
  out, and with buried_walls_only so are the floor and the part's own faces.
"""
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field, replace
import math
import multiprocessing
import os
import signal
import time

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from . import native
from .camera import canonical_spin, pixel_roi
from .cloud import SUPPORT_DEFAULTS, fit_plane, inside_footprint, scene_cloud, small_planes_kept
from .icp import IcpResult, point_to_plane_icp_batch, visible_model_points
from .ppf import PPFModel, cluster_poses, pose_difference
from .template import voxel_representatives
from .verify import below_support_planes, depth_check, suppress_duplicates

DEFAULTS = dict(
    # Scene cloud (shared by all classes; see cloud.scene_cloud). Distances in metres.
    roi=None, min_z=.07, max_z=.5, edge_jump=.005, point_voxel=.001, normal_radius=.0025,
    plane_threshold=.0015, plane_min_points=400, max_planes=6,
    # A plane needs plane_min_points in one patch whose points are this close
    # (coarse cloud, 4 x point_voxel); coplanar tops of separate parts are not a plane.
    plane_connect_radius=.01,
    cluster_radius=.003, cluster_min_points=40,
    **SUPPORT_DEFAULTS,
    require_support=True,         # parts must project over a validated support (see support_footprint)
    # PPF voting (voxel and translation in metres, angles in degrees)
    ppf_voxel=.0025, ppf_angle_step_deg=12., ppf_alpha_bins=30, ppf_reference_step=4,
    ppf_max_pairs_per_reference=600, ppf_max_hypotheses=24, ppf_hypotheses_per_cluster=6,
    cluster_translation=.006, cluster_angle_deg=15.,
    max_hypotheses_total=4000,    # bounds pathological scenes only
    explained_fraction=.85,       # a cluster this covered by tracked parts is not searched again
    # ICP and acceptance (metres; fitness, violation and plane fractions in 0..1)
    icp_voxel=.0012, icp_distances=(.006, .003, .0015), icp_iterations=12,
    min_fitness=.6, max_rmse=.0015, min_inliers=120, depth_tolerance=.003,
    max_violation=.1, max_below_plane=.05, below_plane_tolerance=.002,
    max_detections=100, duplicate_overlap=.5,
    occlusion_aware_fitness=True,
    interpenetration=.25,         # fraction of surface two accepted parts may share
    noise_reference=.0008,        # depth noise (m) the thresholds were tuned for
    noise_max_scale=1.35,
    fine_voxel=.0007,
    # A part's silhouette is surrounded by depth steps; a fit on a larger surface is not.
    max_boundary_continuity=.5, boundary_ring_px=4, boundary_tolerance=.004,
    # Objects with large flat faces vote on a cloud where planes no larger than
    # keep_planes_max_extent are put back. In the below-plane check such a plane is
    # the object's own face, and ignored, when own_face_fraction of it is explained.
    keep_planes=False, keep_planes_max_extent=.25, own_face_fraction=.5,
    # Planes are infinite; a plane only counts in the below-plane check where it has at
    # least this many (coarse) points within the object's reach.
    plane_near_points=20,
    # Between classes: a detection loses if this fraction of its points is claimed.
    class_overlap=.3,
    # Optional full-bin and wall checks (see the module docstring).
    min_inliers_floor=None, inlier_reference_z=.4,
    axis_max_elevation_deg=None, axis_hypothesis_slack_deg=15.,
    edge_reference_fraction=0., edge_radius=.008,
    max_on_support=None, on_support_distance=.005,
    boundary_voxel=.002, max_on_wall=.5, on_wall_distance=.006, support_from_box=True, box_from_walls=True,
    region_split=True, region_split_factor=2., region_hypotheses=6, region_max=250,
    max_outside_box=.08, outside_box_tolerance=.006,
    max_buried=.04, buried_distance=.004, buried_behind=.004, buried_min_plane=.15, buried_walls_only=True,
)

# Keys that describe the scene cloud; shared by every class of a MultiDetector.
SCENE_KEYS = ('roi', 'min_z', 'max_z', 'edge_jump', 'point_voxel', 'normal_radius',
              'plane_threshold', 'plane_min_points', 'max_planes', 'plane_connect_radius', 'cluster_radius',
              'cluster_min_points') + tuple(SUPPORT_DEFAULTS) + ('require_support',)
# Thread-count variables of the numeric libraries, set to 1 in worker processes.
BLAS_THREADS = ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS')


@dataclass
class Detection:
    """One accepted object pose with its scores."""
    pose: np.ndarray       # 4 x 4 model -> camera optical frame
    score: float
    fitness: float
    rmse: float
    inliers: np.ndarray    # indices into the cloud the class voted on
    votes: float
    violation: float
    class_id: str = ''
    support: np.ndarray = None        # scene points on the posed model, as voxel-thinned
                                      # cloud indices; used to settle conflicts between classes
    inlier_points: np.ndarray = None  # N x 3 optical frame, the support points


@dataclass
class DetectionStats:
    """Counters and timings of one detection run (rejected: reason -> count, seconds: stage -> s)."""
    scene_points: int = 0
    hypotheses: int = 0
    refined: int = 0
    accepted: int = 0
    rejected: dict = field(default_factory=dict)
    seconds: dict = field(default_factory=dict)

    def reject(self, reason):
        """Count one rejection for the given reason."""
        self.rejected[reason] = self.rejected.get(reason, 0) + 1


def scale_config(config, noise):
    """Copy of config with ICP distances and tolerances widened for a noisy frame.

    The scale is noise / noise_reference (noise in metres), clipped to [1, noise_max_scale].
    """
    c = dict(config)
    if noise and c.get('noise_reference', 0) > 0:
        scale = float(np.clip(noise / c['noise_reference'], 1., c['noise_max_scale']))
        if scale > 1:
            c['icp_distances'] = tuple(float(v) * scale for v in c['icp_distances'])
            for key in ('max_rmse', 'depth_tolerance', 'below_plane_tolerance'):
                c[key] = c[key] * scale
    return c


def support_footprint(scene, intrinsics, min_points=200):
    """Image regions over the validated supports: the convex hull of each support's points.

    A part rests on a support (bin floor, table) or on parts lying on it, so its centre
    projects inside one of these regions. Returns a predicate on optical-frame points, or None
    when the frame shows no support (then nothing is rejected).
    """
    hulls = [hull for hull in getattr(scene, 'footprints', None) or [] if hull is not None]
    if not hulls:
        return None

    def inside(point):
        return any(inside_footprint(hull, intrinsics, point) for hull in hulls)
    return inside


def boundary_continuity(pose, points, normals, depth, intrinsics, ring_px=4, tolerance=.004):
    """Fraction of the ring just outside the posed model's silhouette where the measured surface
    continues at the model's depth.

    A part is separated from its surroundings by depth steps: around its silhouette the camera
    sees farther background, or something in front of it. A small part fitted on a feature of
    a larger surface has that surface continuing all around it. Ring pixels with something in
    front, or without depth, are not counted. ring_px is in pixels, tolerance in metres.
    """
    visible = visible_model_points(pose, points, normals, intrinsics)
    if len(visible) < 10:
        return 0.
    moved = points[visible] @ pose[:3, :3].T + pose[:3, 3]
    uv = np.round(intrinsics.project(moved)).astype(int)
    pad = ring_px + 4
    low = np.maximum(uv.min(axis=0) - pad, 0)
    high = np.minimum(uv.max(axis=0) + pad + 1, [intrinsics.width, intrinsics.height])
    if np.any(high - low < 3):
        return 0.
    shape = (high[1] - low[1], high[0] - low[0])
    model = np.full(shape, np.inf)
    rows, cols = uv[:, 1] - low[1], uv[:, 0] - low[0]
    inside = (rows >= 0) & (rows < shape[0]) & (cols >= 0) & (cols < shape[1])
    np.minimum.at(model, (rows[inside], cols[inside]), moved[inside, 2])
    # Model samples are a few pixels apart: close the gaps to get the silhouette and its depth.
    model = ndimage.minimum_filter(model, size=3)
    footprint = np.isfinite(model)
    footprint = ndimage.binary_closing(footprint, iterations=2) | footprint
    near_depth = ndimage.minimum_filter(np.where(footprint, model, np.inf), size=2 * ring_px + 1)
    ring = ndimage.binary_dilation(footprint, iterations=ring_px) & ~footprint
    measured = depth[low[1]:high[1], low[0]:high[0]]
    use = ring & np.isfinite(measured) & np.isfinite(near_depth)
    if use.sum() < 10:
        return 0.
    difference = measured[use] - near_depth[use]
    continuous = np.abs(difference) <= tolerance
    background = difference > tolerance
    judged = continuous.sum() + background.sum()
    return float(continuous.sum() / judged) if judged else 0.


def use_gpu():
    """True unless the GPU switch environment variables are set to something other than '1'."""
    return os.environ.get('BIN_PICKING_GPU', '1') == '1'


def batch_icp(poses, points, normals, cloud, intrinsics, distances, iterations, axis):
    """ICP from many starting poses, on the GPU when available; returns ([IcpResult], used_gpu)."""
    if not len(poses) or not len(cloud.points):
        return [IcpResult(p.copy(), 0., np.inf, 0, np.zeros(0, int)) for p in poses], False
    if native.BATCH_LIB is not None:
        results, gpu = native.icp_batch_fast(poses, points, normals, cloud.points, cloud.normals,
                                             intrinsics, distances, iterations, axis, use_gpu=use_gpu())
        return [IcpResult(*r) for r in results], gpu
    return point_to_plane_icp_batch(poses, points, normals, cloud.points, cloud.normals, intrinsics,
                                    distances=tuple(distances), iterations=iterations,
                                    symmetry_axis=axis), False


def posed_points(detections, surfaces):
    """[(surface points, normals, score, support size)] of each detection in the optical frame, or None.

    surfaces[class_id] = (points, normals) model surface samples.
    """
    known = [(surfaces[d.class_id][0] @ d.pose[:3, :3].T + d.pose[:3, 3],
              surfaces[d.class_id][1] @ d.pose[:3, :3].T, float(d.score), len(d.support))
             for d in detections if d.class_id in surfaces]
    return known or None


def shared_surface(points, normals, tree, other_normals, distance, depth=.002, reach=.05):
    """Fraction of a posed surface that another posed part already occupies.

    A sample counts when it lies on the other surface (within `distance`, same outward
    direction) or inside the other part: more than `depth` behind its nearest surface sample,
    along that sample's outward normal. A duplicate shifted along its axis shares surface; a
    small part fitted into a larger one lies inside it; two touching parts face each other and
    do neither. tree holds the other part's posed surface samples, other_normals their outward
    normals.
    """
    if not len(points):
        return 0.
    near, index = tree.query(points, distance_upper_bound=reach)
    close = np.isfinite(near)
    taken = np.zeros(len(points), dtype=bool)
    if close.any():
        other = tree.data[index[close]]
        outward = other_normals[index[close]]
        same = (near[close] <= distance) & (np.einsum('ij,ij->i', normals[close], outward) > .5)
        inside = np.einsum('ij,ij->i', points[close] - other, outward) < -depth
        taken[close] = same | inside
    return float(taken.mean())


def centre_in_roi(pose, centre, intrinsics, roi):
    """True if the posed model centre projects inside the searched image region (roi)."""
    centre = pose[:3, :3] @ centre + pose[:3, 3]
    if not np.isfinite(centre).all() or centre[2] <= 0:
        return False
    col, row = intrinsics.project([centre])[0]
    r0, r1, c0, c1 = (pixel_roi(roi, intrinsics.width, intrinsics.height) or
                      (0, intrinsics.height, 0, intrinsics.width))
    return (max(0, r0) <= row < min(r1, intrinsics.height) and
            max(0, c0) <= col < min(c1, intrinsics.width))


def _suppress_same_pose(detections, template, c):
    """Keep detections whose model centres are farther than cluster_translation from every kept one."""
    kept = []
    for detection in detections:
        if all(pose_difference(detection.pose, other.pose, template.bbox_center,
                               template.symmetry_axis)[0] > c['cluster_translation']
               for other in kept):
            kept.append(detection)
    return kept


def dominant_planes(points, distance, count=2, min_share=.15, iterations=64, seed=0):
    """[(normal toward the camera, offset)] of up to count planes, most supported first.

    Each plane must hold at least min_share of the points within distance (metres).
    """
    random = np.random.default_rng(seed)
    sample = points[random.choice(len(points), min(len(points), 2000), replace=False)] if len(points) else points
    planes = []
    for _ in range(count):
        if len(sample) < max(10, min_share * len(points)):
            break
        picks = random.integers(0, len(sample), size=(iterations, 3))
        a, b, c = sample[picks[:, 0]], sample[picks[:, 1]], sample[picks[:, 2]]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        good = lengths > 1e-12
        if not good.any():
            break
        normals, a = normals[good] / lengths[good, None], a[good]
        counts = (np.abs((sample - a[:, None, :]) @ normals[:, :, None])[..., 0] < distance).sum(axis=1)
        best = int(np.argmax(counts))
        on = np.abs((sample - a[best]) @ normals[best]) < distance
        normal, offset = fit_plane(sample[on], -sample[on].mean(axis=0))
        if np.mean(np.abs(points @ normal + offset) < distance) < min_share:
            break
        planes.append((normal, offset))
        sample = sample[np.abs(sample @ normal + offset) >= distance]
    return planes


def surface_variation(points, normals, radius):
    """Per point, the mean 1 - |n . n_neighbour| within radius: 0 on a flat face, larger on edges and bends."""
    pairs = cKDTree(points).query_pairs(radius, output_type='ndarray')
    total = np.zeros(len(points))
    count = np.zeros(len(points))
    if len(pairs):
        bend = 1. - np.abs(np.einsum('ij,ij->i', normals[pairs[:, 0]], normals[pairs[:, 1]]))
        for side in (0, 1):
            total += np.bincount(pairs[:, side], bend, len(points))
            count += np.bincount(pairs[:, side], minlength=len(points))
    return total / np.maximum(count, 1)


def edge_first_order(points, normals, step, fraction, radius):
    """Permutation of the points whose every step-th entry (the PPF reference points) is one of the
    highest-variation points for `fraction` of the slots, and spread uniformly otherwise.
    """
    n = len(points)
    slots = np.arange(0, n, step)
    edges = min(len(slots), int(round(fraction * len(slots))))
    if edges == 0:
        return np.arange(n)
    ranked = np.argsort(-surface_variation(points, normals, radius), kind='stable')
    chosen = ranked[:edges]
    others = np.sort(ranked[edges:])
    spread = others[np.unique(np.linspace(0, len(others) - 1, len(slots) - edges).round().astype(int))] \
        if len(slots) > edges and len(others) else np.array([], int)
    references = np.concatenate([chosen, spread])
    rest = np.setdiff1d(np.arange(n), references)
    order = np.empty(n, int)
    filler = np.ones(n, bool)
    filler[slots[:len(references)]] = False
    order[slots[:len(references)]] = references
    order[filler] = rest
    return order


class TemplateDetector:
    """Detector of one object class over a shared scene cloud (see the module docstring).

    config overrides DEFAULTS (None values are ignored). The template is subsampled for PPF
    (ppf_voxel), ICP (icp_voxel), the dense refinement (fine_voxel) and surface tests.
    """

    defaults = DEFAULTS

    def __init__(self, template, config=None):
        self.template = template
        self.config = dict(self.defaults)
        self.config.update({k: v for k, v in (config or {}).items() if v is not None})
        c = self.config
        points, normals = template.subsample(c['ppf_voxel'])
        self.ppf = PPFModel(points, normals, distance_step=c['ppf_voxel'],
                            angle_step=np.deg2rad(c['ppf_angle_step_deg']),
                            alpha_bins=c['ppf_alpha_bins'], symmetry_axis=template.symmetry_axis)
        self.icp_points, self.icp_normals = template.subsample(c['icp_voxel'])
        self.fine_points, self.fine_normals = template.subsample(min(c['icp_voxel'], c['fine_voxel']))
        self.surface = template.subsample(max(c['icp_voxel'], .002))
        self.last_stats = DetectionStats()
        self.last_gpu = False

    def detect(self, depth, intrinsics):
        """Run this class alone on one frame (no bin boundary, no class competition): (detections, scene).

        depth: H x W float metres (NaN invalid); intrinsics: camera.Intrinsics.
        """
        stats = DetectionStats()
        clock = time.perf_counter()
        scene = scene_cloud(depth, intrinsics, self.config, keep_planes=self.config['keep_planes'])
        stats.seconds['scene'] = time.perf_counter() - clock
        return self.candidates(scene, depth, intrinsics, stats), scene

    def candidates_plain(self, scene, depth, intrinsics, stats=None, known=None):
        """Candidates of this class on a prepared scene, with thresholds scaled to the frame noise."""
        saved = self.config
        self.config = scale_config(self.config, getattr(scene, 'noise', None))
        try:
            return self._candidates(scene, depth, intrinsics, stats or DetectionStats(), known)
        finally:
            self.config = saved

    def _planes_that_count(self, pose, cloud, support, keep_planes):
        """Local supports (_local_planes) plus every validated support whose image footprint contains
        the part: next to a large part little floor is visible, and with too few points no local
        plane would be tested, so a part sunk into the floor could otherwise pass.
        """
        planes = self._local_planes(pose, cloud, support, keep_planes)
        footprints = getattr(self, '_footprints', None)
        if keep_planes or not footprints:
            return planes
        centre = pose[:3, :3] @ self.template.bbox_center + pose[:3, 3]
        for plane, hull in zip(cloud.planes, footprints):
            if inside_footprint(hull, self._intrinsics, centre):
                planes.append(plane)
        return planes

    def _vote_plain(self, points, normals):
        """Raw PPF pose hypotheses of one scene cluster."""
        c = self.config
        return self.ppf.vote(points, normals, reference_step=c['ppf_reference_step'],
                             max_pairs_per_reference=c['ppf_max_pairs_per_reference'])

    def _distinct_plain(self, hypotheses, results):
        """(hypothesis, ICP result) pairs to verify."""
        return zip(hypotheses, results)

    def _boundary_model_plain(self):
        """Model points whose projection gives the silhouette in boundary_continuity."""
        return self.icp_points, self.icp_normals

    def _cluster_hypotheses_plain(self, cloud, members):
        """Lists of pose hypotheses (best first) for one scene cluster; one list in the plain version."""
        c = self.config
        raw = self._vote(cloud.points[members], cloud.normals[members])
        return [cluster_poses(raw, self.template.bbox_center, c['cluster_translation'],
                              np.deg2rad(c['cluster_angle_deg']), self.template.symmetry_axis,
                              c['ppf_hypotheses_per_cluster'])]


    def _min_cluster_points_plain(self):
        """Clusters smaller than this are not searched."""
        return self.config['min_inliers']

    def _enough_inliers_plain(self, result, check=None):
        """Inlier test, called after ICP (check None) and again after the depth check."""
        return check is not None or len(result.inliers) >= self.config['min_inliers']

    def _explained(self, cloud, known):
        """Mask of cloud points already explained by known (tracked) parts, or None."""
        if not known:
            return None
        radius = max(2 * self.config['icp_distances'][-1], .003)
        distance, _ = cKDTree(np.concatenate([points for points, _, _, _ in known])).query(
            cloud.points, distance_upper_bound=radius)
        return np.isfinite(distance)

    def _candidates(self, scene, depth, intrinsics, stats, known):
        """Vote, refine, verify and suppress duplicates on one scene; returns accepted Detections."""
        c = self.config
        axis = self.template.symmetry_axis
        self._footprints, self._intrinsics = getattr(scene, 'footprints', None), intrinsics
        self._scene = scene
        keep_planes = c['keep_planes'] and getattr(scene, 'full', None) is not None
        cloud = small_planes_kept(scene, c['keep_planes_max_extent'], c) if keep_planes else scene
        stats.scene_points = len(cloud.points)
        stats.skipped_clusters = 0
        if len(cloud.points) < self._min_cluster_points():
            self.last_stats = stats
            return []

        clock = time.perf_counter()
        explained = self._explained(cloud, known)
        coarse = voxel_representatives(cloud.points, c['ppf_voxel'])
        sizes = np.bincount(cloud.labels)
        per_cluster = []
        for label in np.unique(cloud.labels[coarse]):
            members = coarse[cloud.labels[coarse] == label]
            if len(members) < 10 or sizes[label] < self._min_cluster_points():
                continue
            if explained is not None:
                if explained[cloud.labels == label].mean() >= c['explained_fraction']:
                    stats.skipped_clusters += 1
                    continue
                # Vote only with points the tracked parts do not explain yet.
                members = members[~explained[members]]
                if len(members) < 10:
                    continue
            per_cluster += self._cluster_hypotheses(cloud, members)
        hypotheses = []
        for rank in range(c['ppf_hypotheses_per_cluster']):
            hypotheses += sorted((h[rank] for h in per_cluster if len(h) > rank), key=lambda h: -h.votes)
        boundary = getattr(scene, 'box_boundary', None)
        if boundary is not None and boundary.active:
            hypotheses = [h for h in hypotheses if boundary.contains(
                h.pose[:3, :3] @ self.template.bbox_center + h.pose[:3, 3],
                c.get('box_boundary_margin', 0.003))]
        hypotheses = [h for h in hypotheses if self._admissible(h.pose, hypothesis=True)]
        cap = min(max(c['ppf_max_hypotheses'], c['ppf_hypotheses_per_cluster'] * len(per_cluster)),
                  c['max_hypotheses_total'])
        hypotheses = hypotheses[:cap]
        stats.hypotheses = len(hypotheses)
        stats.seconds['ppf'] = time.perf_counter() - clock

        clock = time.perf_counter()
        results, self.last_gpu = batch_icp([h.pose for h in hypotheses], self.icp_points, self.icp_normals,
                                           cloud, intrinsics, c['icp_distances'], c['icp_iterations'], axis)
        stats.seconds['icp'] = time.perf_counter() - clock
        clock = time.perf_counter()
        tree = None
        candidates = []
        for hypothesis, result in self._distinct(hypotheses, results):
            stats.refined += 1
            if result.rmse > c['max_rmse']:
                stats.reject('rmse')
                continue
            if not self._enough_inliers(result):
                stats.reject('inliers')
                continue
            if not self._admissible(result.pose):
                stats.reject('pose_prior')
                continue
            fitness_floor = .5 * c['min_fitness'] if c['occlusion_aware_fitness'] else c['min_fitness']
            if result.fitness < fitness_floor:
                stats.reject('fitness')
                continue
            check = depth_check(result.pose, self.icp_points, self.icp_normals, depth, intrinsics,
                                c['depth_tolerance'])
            fitness = result.fitness
            if c['occlusion_aware_fitness']:
                fitness = min(1., result.fitness * result.visible / max(1, result.visible - check.occluded))
            if fitness < c['min_fitness']:
                stats.reject('fitness')
                continue
            if not self._enough_inliers(result, check):
                stats.reject('inliers')
                continue
            if check.violation_ratio > c['max_violation']:
                stats.reject('free_space')
                continue
            tree = tree if tree is not None else cKDTree(cloud.points)
            support = self._support(result.pose, cloud, tree)
            planes = self._planes_that_count(result.pose, cloud, support, keep_planes)
            if below_support_planes(result.pose, self.icp_points, planes,
                                    c['below_plane_tolerance']) > c['max_below_plane']:
                stats.reject('below_plane')
                continue
            reason = self._rejected(result, cloud)
            if reason:
                stats.reject(reason)
                continue
            if boundary_continuity(result.pose, *self._boundary_model(), depth, intrinsics,
                                   c['boundary_ring_px'], c['boundary_tolerance']) > c['max_boundary_continuity']:
                stats.reject('boundary')
                continue
            pose = canonical_spin(result.pose, axis) if axis is not None else result.pose
            candidates.append(Detection(pose, float(fitness * (1 - check.violation_ratio)), fitness,
                                        result.rmse, result.inliers, hypothesis.votes, check.violation_ratio,
                                        self.template.class_id, cloud.index[support], cloud.points[support]))
        if known and candidates:
            # A tracked part already occupies that space: a candidate sharing its surface or lying
            # inside it is the same part fitted again, or a smaller part fitted on a feature of it.
            # Candidates are ranked like tracks (sqrt(score) x supported points, tracks favoured): only
            # a better explanation passes.
            distance = max(c['icp_distances'][-1], .002)
            trees = [(cKDTree(points), normals, points.mean(axis=0), np.sqrt(max(score, 0.)) * count * 1.3)
                     for points, normals, score, count in known]

            def blocked(detection):
                own = self.surface[0] @ detection.pose[:3, :3].T + detection.pose[:3, 3]
                own_normals = self.surface[1] @ detection.pose[:3, :3].T
                centre = own.mean(axis=0)
                rank = np.sqrt(max(detection.score, 0.)) * len(detection.support)
                for tree, normals, other_centre, other_rank in trees:
                    if np.linalg.norm(centre - other_centre) > self.template.diameter + .05:
                        continue
                    if (other_rank >= rank and
                            shared_surface(own, own_normals, tree, normals, distance) > c['interpenetration']):
                        return True
                return False
            candidates = [d for d in candidates if not blocked(d)]
        accepted = suppress_duplicates(candidates, c['duplicate_overlap'])
        accepted = _suppress_same_pose(accepted, self.template, c)
        accepted = suppress_interpenetrating(accepted, {self.template.class_id: self.surface},
                                             {self.template.class_id: self.template}, c['interpenetration'],
                                             max(c['icp_distances'][-1], .002))[:c['max_detections']]
        stats.seconds['verify'] = time.perf_counter() - clock
        clock = time.perf_counter()
        accepted = self._refine_fine(accepted, cloud, depth, intrinsics, keep_planes, tree)
        stats.seconds['fine'] = time.perf_counter() - clock
        stats.accepted = len(accepted)
        self.last_stats = stats
        return accepted

    def _refine_fine(self, detections, cloud, depth, intrinsics, keep_planes, tree):
        """Conservative dense refinement of all detections in one ICP batch.

        A refined pose is kept only when it fits better on the same samples and claims no new support.
        """
        if not detections:
            return detections
        c = self.config
        points, normals = self.fine_points, self.fine_normals
        axis = self.template.symmetry_axis
        tree = tree if tree is not None else cKDTree(cloud.points)
        limit = c['icp_distances'][-1]
        results, _ = batch_icp([d.pose for d in detections], points, normals, cloud, intrinsics,
                               (limit * 1.5, limit), 8, axis)

        def quality(pose):
            visible = visible_model_points(pose, points, normals, intrinsics)
            moved = points[visible] @ pose[:3, :3].T + pose[:3, 3]
            distance = tree.query(moved)[0]
            error = np.mean(np.minimum(distance, limit) ** 2) if len(distance) else np.inf
            fitness = float(np.mean(distance <= limit)) if len(distance) else 0.
            return error, fitness

        output = []
        for detection, result in zip(detections, results):
            before, fit_before = quality(detection.pose)
            after, fit_after = quality(result.pose)
            check = depth_check(result.pose, points, normals, depth, intrinsics, c['depth_tolerance'])
            old_check = depth_check(detection.pose, points, normals, depth, intrinsics, c['depth_tolerance'])
            translation, angle = pose_difference(result.pose, detection.pose, self.template.bbox_center, axis)
            moved_before = points @ detection.pose[:3, :3].T + detection.pose[:3, 3]
            moved_after = points @ result.pose[:3, :3].T + result.pose[:3, 3]
            displacement = np.linalg.norm(moved_after - moved_before, axis=1).max()
            if (after < before and fit_after >= fit_before - .01 and result.rmse <= c['max_rmse'] and
                    len(result.inliers) >= c['min_inliers'] and
                    check.violation_ratio <= min(c['max_violation'], old_check.violation_ratio + .01) and
                    check.support_ratio >= old_check.support_ratio - .01 and
                    translation <= limit and angle <= np.deg2rad(8) and displacement <= limit):
                distance = cKDTree(moved_after).query(detection.inlier_points)[0]
                supported = distance <= max(limit, c['icp_voxel'])
                support = self._support(result.pose, cloud, tree)
                planes = self._planes_that_count(result.pose, cloud, support, keep_planes)
                below = below_support_planes(result.pose, points, planes, c['below_plane_tolerance'])
                if supported.sum() >= .95 * len(supported) and below <= c['max_below_plane']:
                    pose = canonical_spin(result.pose, axis) if axis is not None else result.pose
                    detection = replace(detection, pose=pose, rmse=result.rmse,
                                        score=detection.fitness * (1 - check.violation_ratio),
                                        violation=check.violation_ratio, inliers=result.inliers,
                                        support=detection.support[supported],
                                        inlier_points=detection.inlier_points[supported])
            output.append(detection)
        return output

    def _support(self, pose, cloud, tree):
        """Indices of scene points within the final ICP distance of the posed model surface."""
        c = self.config
        radius = max(c['icp_distances'][-1], c['icp_voxel'])
        centre = pose[:3, :3] @ self.template.bbox_center + pose[:3, 3]
        near = np.asarray(tree.query_ball_point(centre, self.template.diameter / 2 + radius),
                          dtype=np.int64)
        if len(near) == 0:
            return near
        moved = self.icp_points @ pose[:3, :3].T + pose[:3, 3]
        distance, _ = cKDTree(moved).query(cloud.points[near], distance_upper_bound=radius)
        return np.sort(near[np.isfinite(distance)])

    def _local_planes(self, pose, cloud, support, keep_planes):
        """Planes to test the pose against: near the object and not its own faces.

        With keep_planes, supports were removed from the cloud, so they have no points here and
        are always tested; a small plane mostly covered by the detection is one of its faces.
        """
        c = self.config
        centre = pose[:3, :3] @ self.template.bbox_center + pose[:3, 3]
        reach = self.template.diameter / 2 + .01
        if keep_planes:
            mine = np.zeros(len(cloud.points), dtype=bool)
            mine[support] = True
        model = None
        planes = []
        for number, (normal, offset) in enumerate(cloud.planes):
            if cloud.plane_points is not None:
                points = cloud.plane_points[number]
                near = np.linalg.norm(points - centre, axis=1) < reach
                if near.sum() < c['plane_near_points']:
                    continue
                # Only the plane points around the object, not on it, show where the support is here.
                # Real depth is slightly curved, so a support is fitted as several tilted planes; extended
                # from far away, one may pass through the tops of the parts, whose points are then its
                # inliers there.
                if model is None:
                    model = cKDTree(self.icp_points @ pose[:3, :3].T + pose[:3, 3])
                around = points[near]
                off_model = model.query(around)[0] > max(c['icp_distances'][-1], 2 * c['plane_threshold'])
                if off_model.sum() < c['plane_near_points']:
                    continue
                normal, offset = fit_plane(around[off_model], normal)
            if keep_planes:
                on = np.abs(cloud.points @ normal + offset) < c['plane_threshold']
                if on.sum() and (mine & on).sum() / on.sum() >= c['own_face_fraction']:
                    continue
            planes.append((normal, offset))
        return planes

    def _boundary_model(self):
        """Model samples used for silhouettes: boundary_voxel sampling when finer than icp_voxel."""
        voxel = self.config['boundary_voxel']
        if voxel is None or voxel >= self.config['icp_voxel']:
            return self._boundary_model_plain()
        if getattr(self, '_boundary_points', None) is None:
            self._boundary_points = self.template.subsample(voxel)
        return self._boundary_points

    def _floor_normal(self):
        """Normal of the bin floor (box_boundary), else of the largest removed plane, else None."""
        scene = getattr(self, '_scene', None)
        boundary = getattr(scene, 'box_boundary', None)
        if boundary is not None and boundary.floor is not None:
            return np.asarray(boundary.floor[0], float)
        planes = getattr(scene, 'planes', None)
        if planes:
            return np.asarray(planes[0][0], float)
        return None

    def _vote(self, points, normals):
        """PPF voting, with edge-first reference ordering when edge_reference_fraction > 0."""
        c = self.config
        step = max(1, int(c['ppf_reference_step']))
        if c['edge_reference_fraction'] > 0 and len(points) > step:
            order = edge_first_order(points, normals, step, c['edge_reference_fraction'], c['edge_radius'])
            points, normals = points[order], normals[order]
        return self._vote_plain(points, normals)

    def _admissible(self, pose, hypothesis=False):
        """Pose prior: a symmetry axis may rise at most axis_max_elevation_deg above the floor."""
        c = self.config
        axis = self.template.symmetry_axis
        if c['axis_max_elevation_deg'] is None or axis is None:
            return True
        floor = self._floor_normal()
        if floor is None:
            return True
        limit = c['axis_max_elevation_deg'] + (c['axis_hypothesis_slack_deg'] if hypothesis else 0.)
        along = abs(float((pose[:3, :3] @ axis) @ floor)) / np.linalg.norm(floor)
        return np.degrees(np.arcsin(min(1., along))) <= limit

    def candidates(self, scene, depth, intrinsics, stats=None, known=None):
        """Candidates of this class on a prepared scene (see candidates_plain); keeps depth for _buried."""
        self._depth = depth   # used by _buried
        return self.candidates_plain(scene, depth, intrinsics, stats, known)

    def _rejected(self, result, cloud):
        """Name of the full-bin check that rejects the fit (on_wall, outside_box, buried, on_support), or None."""
        if self._on_wall(result, cloud):
            return 'on_wall'
        if self._outside_box(result):
            return 'outside_box'
        if self._buried(result, cloud):
            return 'buried'
        c = self.config
        scene = getattr(self, '_scene', None)
        planes = list(getattr(scene, 'planes', None) or [])
        boundary = getattr(scene, 'box_boundary', None)
        if boundary is not None and boundary.floor is not None:
            planes.append(boundary.floor)
        if c['max_on_support'] is None or not planes or not len(result.inliers):
            return None
        points = cloud.points[result.inliers]
        on = np.zeros(len(points), bool)
        for normal, offset in planes:
            on |= np.abs(points @ np.asarray(normal) + offset) <= c['on_support_distance']
        return 'on_support' if on.mean() > c['max_on_support'] else None

    def _on_wall(self, result, cloud):
        """True if most matched points lie on a bin wall plane (max_on_wall)."""
        c = self.config
        walls = getattr(getattr(self, '_scene', None), 'wall_planes', None)
        if c['max_on_wall'] is None or not walls or not len(result.inliers):
            return False
        points = cloud.points[result.inliers]
        on = np.zeros(len(points), bool)
        for normal, offset in walls:
            on |= np.abs(points @ normal + offset) <= c['on_wall_distance']
        return on.mean() > c['max_on_wall']

    def _outside_box(self, result):
        """True if too many model points lie outside the walls of a known-size bin (max_outside_box)."""
        c = self.config
        boundary = getattr(getattr(self, '_scene', None), 'box_boundary', None)
        # Only a bin held to its known size: a box measured in one frame can cut through a part.
        if c['max_outside_box'] is None or not getattr(boundary, 'active', False) or not getattr(boundary, 'known', False):
            return False
        pose = result.pose
        moved = self.icp_points @ pose[:3, :3].T + pose[:3, 3]
        outside = np.zeros(len(moved), bool)
        # Walls only: the detected floor can lie a few mm above the bottom of the parts on it, and
        # parts sunk into it are handled by the below-plane check.
        for normal, offset in boundary.constraints:
            outside |= moved @ normal + offset < -c['outside_box_tolerance']
        return outside.mean() > c['max_outside_box']

    def _buried(self, result, cloud):
        """True if most of the visible model lies behind the surface its matched points lie on (max_buried)."""
        return self.config['max_buried'] is not None and self._buried_fraction(result, cloud) > self.config['max_buried']

    def _buried_fraction(self, result, cloud):
        """Fraction of the visible model points behind a surface that its matched points lie on and that is seen in front."""
        c = self.config
        depth = getattr(getattr(self, '_scene', None), 'raw_depth', None)   # unmasked depth (MultiDetector)
        depth = getattr(self, '_depth', None) if depth is None else depth
        intrinsics = getattr(self, '_intrinsics', None)
        if depth is None or intrinsics is None or len(result.inliers) < 10:
            return 0.
        # The surfaces the matched points lie on; on a wall's top edge, its face and its rim.
        matched = cloud.points[result.inliers]
        planes = dominant_planes(matched, c['buried_distance'], min_share=c['buried_min_plane'])
        # Only a wall (steep) or the top of the rim: on real depth a part resting on the floor reads a
        # few mm under it (handled by below_plane), and a part's own faces can hide it where the CAD
        # model differs from the real part.
        boundary = getattr(getattr(self, '_scene', None), 'box_boundary', None)
        floor = getattr(boundary, 'floor', None)
        if c['buried_walls_only'] and floor is not None:
            up, height = np.asarray(floor[0], float), float(floor[1])
            rim = getattr(getattr(boundary, 'geometry', None), 'rim', None)
            kept = []
            for n, d in planes:
                level = np.median(matched[np.abs(matched @ n + d) <= c['buried_distance']] @ up + height)
                steep = abs(n @ up) < math.cos(math.radians(60))
                rim_top = rim is not None and abs(n @ up) > math.cos(math.radians(25)) and level > rim - .03
                if steep or rim_top:
                    kept.append((n, d))
            planes = kept
        if not planes:
            return 0.
        pose = result.pose
        visible = visible_model_points(pose, self.icp_points, self.icp_normals, intrinsics)
        if len(visible) < 10:
            return 0.
        moved = self.icp_points[visible] @ pose[:3, :3].T + pose[:3, 3]
        uv = np.round(intrinsics.project(moved)).astype(int)
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < depth.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < depth.shape[0])
        measured = np.full(len(moved), np.nan)
        measured[inside] = depth[uv[inside, 1], uv[inside, 0]]
        # Points the part hides itself are not seen, and the ICP samples are too sparse for
        # visible_model_points to drop them all; a depth image of the posed model drawn from the
        # fine samples does.
        dense = self._boundary_model()[0] @ pose[:3, :3].T + pose[:3, 3]
        dense_uv = np.round(intrinsics.project(dense)).astype(int)
        low = np.maximum(np.minimum(dense_uv.min(axis=0), uv.min(axis=0)) - 2, 0)
        high = np.minimum(np.maximum(dense_uv.max(axis=0), uv.max(axis=0)) + 3, [depth.shape[1], depth.shape[0]])
        own = np.full((max(1, high[1] - low[1]), max(1, high[0] - low[0])), np.inf)
        keep = (dense_uv >= low).all(axis=1) & (dense_uv < high).all(axis=1)
        np.minimum.at(own, (dense_uv[keep, 1] - low[1], dense_uv[keep, 0] - low[0]), dense[keep, 2])
        own = ndimage.minimum_filter(own, size=3)
        front = np.full(len(moved), np.inf)
        crop = (uv >= low).all(axis=1) & (uv < high).all(axis=1)
        front[crop] = own[uv[crop, 1] - low[1], uv[crop, 0] - low[0]]
        seen_part = front >= moved[:, 2] - c['depth_tolerance']
        if seen_part.sum() < 10:
            return 0.
        with np.errstate(invalid='ignore'):
            hidden = seen_part & (measured < moved[:, 2] - c['depth_tolerance'])
        # The surface seen in front of a hidden model point, on the same ray.
        seen = moved * (np.where(hidden, measured, moved[:, 2]) / moved[:, 2])[:, None]
        buried = np.zeros(len(moved), bool)
        for normal, offset in planes:
            buried |= (hidden & (np.abs(seen @ normal + offset) <= c['buried_distance']) &
                       (moved @ normal + offset < -c['buried_behind']))
        return float(buried.sum() / seen_part.sum())

    def _distinct(self, hypotheses, results):
        """(hypothesis, result) pairs with near-identical refined poses verified only once."""
        # Neighbouring regions send hypotheses of the same part and ICP brings them to one pose:
        # verify each pose once, using its best fit (verification costs far more than the fit).
        if not self.config['region_split'] or len(results) < 2:
            return self._distinct_plain(hypotheses, results)
        centre, axis = self.template.bbox_center, self.template.symmetry_axis
        order = sorted(range(len(results)), key=lambda i: (-results[i].fitness, results[i].rmse))
        kept, centres, directions = [], [], []
        limit = math.cos(math.radians(5.))
        for i in order:
            pose = results[i].pose
            here = pose[:3, :3] @ centre + pose[:3, 3]
            direction = pose[:3, :3] @ axis if axis is not None else pose[:3, :3]
            if centres:
                close = np.linalg.norm(np.array(centres) - here, axis=1) < .003
                if close.any():
                    others = np.array(directions)[close]
                    same = (others @ direction > limit if axis is not None else
                            (np.einsum('nij,ij->n', others, direction) - 1) / 2 > limit)
                    if same.any():
                        continue
            kept.append(i)
            centres.append(here)
            directions.append(direction)
        kept.sort()
        return [(hypotheses[i], results[i]) for i in kept]

    def _seeds(self, cloud, members):
        """Region centres of a cluster larger than region_split_factor visible parts, or None (no split).

        Centres are taken from the top down (highest above the bin floor first), about a third of
        the part diameter apart, at most region_max.
        """
        c = self.config
        # A visible part is about 40 % of the model surface, sampled like the cluster (ppf_voxel).
        boundary = getattr(getattr(self, '_scene', None), 'box_boundary', None)
        if (not c['region_split'] or boundary is None or not boundary.active or
                len(members) <= c['region_split_factor'] * .4 * len(self.ppf.points)):
            return None
        points = cloud.points[members]
        floor = self._floor_normal()
        up = np.array([0., 0., -1.]) if floor is None else floor / np.linalg.norm(floor)
        up = up if up[2] < 0 else -up                     # toward the camera
        tree = cKDTree(points)
        claimed = np.zeros(len(points), bool)
        seeds = []
        for seed in np.argsort(-(points @ up), kind='stable'):
            if claimed[seed]:
                continue
            claimed[tree.query_ball_point(points[seed], .3 * self.template.diameter)] = True
            seeds.append(points[seed])
            if len(seeds) >= c['region_max']:
                break
        return np.array(seeds)

    def _cluster_hypotheses(self, cloud, members):
        """Lists of pose hypotheses for one cluster: one per region when the cluster is split."""
        seeds = self._seeds(cloud, members)
        if seeds is None:
            return self._cluster_hypotheses_plain(cloud, members)
        # One vote over the whole cluster; each hypothesis goes to the region nearest its part
        # centre, and every region keeps its own best ones.
        c = self.config
        raw = self._vote(cloud.points[members], cloud.normals[members])
        if not raw:
            return []
        centre = self.template.bbox_center
        centres = np.array([h.pose[:3, :3] @ centre + h.pose[:3, 3] for h in raw])
        distance, nearest = cKDTree(seeds).query(centres, distance_upper_bound=.6 * self.template.diameter)
        lists = []
        for region in range(len(seeds)):
            mine = [raw[i] for i in np.nonzero((nearest == region) & np.isfinite(distance))[0]]
            if mine:
                lists.append(cluster_poses(mine, centre, c['cluster_translation'], np.deg2rad(c['cluster_angle_deg']),
                                           self.template.symmetry_axis, c['region_hypotheses']))
        return lists

    def _min_cluster_points(self):
        """Smallest cluster searched: min_inliers, or min_inliers_floor when that is lower."""
        floor = self.config['min_inliers_floor']
        return self._min_cluster_points_plain() if floor is None else min(floor, self.config['min_inliers'])

    def _density(self, z):
        """Relative expected scene point density at depth z (metres), at most 1.

        The thinned cloud keeps at most one point per point_voxel, and farther away a pixel covers
        more than that.
        """
        intrinsics = getattr(self, '_intrinsics', None)
        if intrinsics is None or z <= 0:
            return 1.
        return min(1., (intrinsics.fx * self.config['point_voxel'] / z) ** 2)

    def _enough_inliers(self, result, check=None):
        """Inlier test; with min_inliers_floor the requirement scales with the unhidden fraction and density."""
        c = self.config
        floor = c['min_inliers_floor']
        if floor is None:
            return self._enough_inliers_plain(result, check)
        if check is None:
            return len(result.inliers) >= min(floor, c['min_inliers'])
        judged = check.supported + check.violated + check.occluded + check.missing
        unhidden = 1. - check.occluded / judged if judged else 1.
        density = min(1., self._density(result.pose[2, 3]) / self._density(c['inlier_reference_z']))
        return len(result.inliers) >= max(min(floor, c['min_inliers']), c['min_inliers'] * unhidden * density)


def suppress_interpenetrating(detections, surfaces, templates, limit, distance, key=None):
    """Drop a detection sharing more than `limit` of its surface with a better one (shared_surface).

    surfaces[class_id] = (points, normals) model surface samples; templates[class_id] gives the
    diameter and centre. Detections are ranked by key (default sqrt(score) x support size).
    """
    key = key or (lambda d: np.sqrt(d.score) * len(d.support))
    ranked = sorted(detections, key=lambda d: -key(d))
    kept, others = [], []
    for detection in ranked:
        template = templates[detection.class_id]
        points, normals = surfaces[detection.class_id]
        own = points @ detection.pose[:3, :3].T + detection.pose[:3, 3]
        own_normals = normals @ detection.pose[:3, :3].T
        centre = detection.pose[:3, :3] @ template.bbox_center + detection.pose[:3, 3]
        clash = False
        for other, (tree, other_normals, other_centre) in zip(kept, others):
            reach = (template.diameter + templates[other.class_id].diameter) / 2
            if np.linalg.norm(centre - other_centre) > reach:
                continue
            if shared_surface(own, own_normals, tree, other_normals, distance) > limit:
                clash = True
                break
        if not clash:
            kept.append(detection)
            others.append((cKDTree(own), own_normals, centre))
    return kept


# Per-process TemplateDetector of a MultiDetector worker.
_worker = None


def _start_worker(template, config, kind=None):
    """Worker initialiser: build the class detector and warm up the GPU if used."""
    global _worker
    # The parent process owns shutdown: Ctrl-C must not kill workers while it waits for the
    # outstanding detection and closes their queues.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    _worker = (kind or TemplateDetector)(template, config)
    if use_gpu() and native.gpu_available():
        # Create the CUDA context and buffers during startup, not in the first search.
        from .camera import Intrinsics
        from .cloud import SceneCloud
        points, normals = _worker.icp_points, _worker.icp_normals
        pose = np.eye(4)
        pose[2, 3] = .4
        cloud = SceneCloud(points @ pose[:3, :3].T + pose[:3, 3], normals.copy(), None, [])
        batch_icp([pose], points, normals, cloud, Intrinsics(400., 400., 320., 240., 640, 480),
                  _worker.config['icp_distances'], 1, template.symmetry_axis)


def _worker_ready():
    """Trivial task used to wait until a worker has started."""
    return True


def _worker_candidates(scene, depth, intrinsics, known):
    """Worker task: candidates of the worker's class; returns (detections, stats, seconds, used_gpu)."""
    clock = time.perf_counter()
    detections = _worker.candidates(scene, depth, intrinsics, known=known)
    return detections, _worker.last_stats, time.perf_counter() - clock, _worker.last_gpu


class MultiDetector:
    """TemplateDetectors of several classes sharing one scene cloud (one process per class when parallel).

    classes: [(Template, overrides dict)] (see parts.PartClass); config: shared settings over
    DEFAULTS. Scene keys in overrides are ignored. ppf_max_hypotheses and
    ppf_hypotheses_per_cluster are multiplied by hypothesis_multiplier. parallel=True uses the
    'forkserver' start method (POSIX only).
    """

    detector_class = TemplateDetector
    defaults = DEFAULTS
    scene_keys = SCENE_KEYS

    def __init__(self, classes, config=None, parallel=True, hypothesis_multiplier=2):
        if hypothesis_multiplier < 1:
            raise ValueError('hypothesis_multiplier must be >= 1')
        self.config = dict(self.defaults)
        self.config.update({k: v for k, v in (config or {}).items() if v is not None})
        self.classes = []
        for template, overrides in classes:
            own = dict(self.config)
            own.update({k: v for k, v in (overrides or {}).items()
                        if v is not None and k not in self.scene_keys})
            for key in ('ppf_max_hypotheses', 'ppf_hypotheses_per_cluster'):
                own[key] = int(own[key] * hypothesis_multiplier)
            self.classes.append((template, own))
        self.surfaces = {t.class_id: t.subsample(max(c['icp_voxel'], .002)) for t, c in self.classes}
        self.detectors, self.pools = [], []
        if parallel:
            # forkserver, not fork: the caller may be a ROS node with DDS threads running. The server
            # imports the detector once and every class worker is forked from it, so workers start
            # without importing NumPy, SciPy and this package again.
            context = multiprocessing.get_context('forkserver')
            context.set_forkserver_preload(sorted({'bin_picking_perception.registration', self.detector_class.__module__}))
            saved = {k: os.environ.get(k) for k in BLAS_THREADS}
            os.environ.update({k: '1' for k in BLAS_THREADS})
            try:
                self.pools = [ProcessPoolExecutor(1, mp_context=context, initializer=_start_worker,
                                                  initargs=(template, own, self.detector_class))
                              for template, own in self.classes]
                ready = [pool.submit(_worker_ready) for pool in self.pools]
                for future in ready:
                    future.result()
            finally:
                for key, value in saved.items():
                    if value is None:
                        os.environ.pop(key, None)
                    else:
                        os.environ[key] = value
        else:
            self.detectors = [self.detector_class(t, own) for t, own in self.classes]
        self._stats, self.last_seconds, self.last_gpu = {}, {}, False
        self.last_scene = None

    @property
    def templates(self):
        """Templates of all classes, in catalogue order."""
        return [template for template, _ in self.classes]

    @property
    def last_stats(self):
        """Per-class DetectionStats of the last detect() call."""
        return dict(self._stats)

    def close(self):
        """Shut down the worker processes."""
        for pool in self.pools:
            pool.shutdown(cancel_futures=True)
        self.pools = []

    def detect(self, depth, intrinsics, known=None, active_classes=None, boundary=None):
        """Verified detections of every active class on one depth frame; returns (detections, scene).

        depth: H x W float32 optical Z in metres (NaN invalid); intrinsics: camera.Intrinsics.
        known: registration.Detection objects already tracked (their surface is not searched
        again); active_classes: class ids to search (default all). boundary: the bin of this frame
        (a box_boundary.BoxBoundary, e.g. from BoxTracker); when None it is found from this frame
        alone. Depth outside the bin is masked before building the scene cloud. Detection poses are
        model -> camera optical frame.
        """
        clock = time.perf_counter()
        selected = set(active_classes) if active_classes is not None else {t.class_id for t, _ in self.classes}
        self._stats = {}
        if boundary is None:
            boundary = self._detect_box(depth, intrinsics)
        whole = depth
        depth = boundary.mask_depth(depth, intrinsics, self.config.get('box_boundary_margin', 0.003))
        keep_planes = any(own['keep_planes'] for t, own in self.classes if t.class_id in selected)
        scene = scene_cloud(depth, intrinsics, self.config, keep_planes=keep_planes)
        scene.box_boundary = boundary
        self._annotate(scene, whole, intrinsics)
        seconds = {'scene': time.perf_counter() - clock}
        known = [d for d in (known or []) if d.class_id in selected]
        known_points = posed_points(known, self.surfaces) if known else None
        candidates, gpu = [], False
        if self.pools:
            futures = [(template, pool.submit(_worker_candidates, scene, depth, intrinsics, known_points))
                       for (template, _), pool in zip(self.classes, self.pools)
                       if template.class_id in selected]
            for template, future in futures:
                found, stats, spent, used = future.result()
                candidates += found
                self._stats[template.class_id] = stats
                seconds[template.class_id] = spent
                gpu |= used
        else:
            for detector in self.detectors:
                if detector.template.class_id not in selected:
                    continue
                start = time.perf_counter()
                candidates += detector.candidates(scene, depth, intrinsics, known=known_points)
                self._stats[detector.template.class_id] = detector.last_stats
                seconds[detector.template.class_id] = time.perf_counter() - start
                gpu |= detector.last_gpu
        accepted = self.resolve_candidates(candidates, intrinsics, scene)
        if boundary.active:
            templates = {t.class_id: t for t, _ in self.classes}
            accepted = [d for d in accepted if boundary.contains(
                d.pose[:3, :3] @ templates[d.class_id].bbox_center + d.pose[:3, 3],
                self.config.get('box_boundary_margin', 0.003))]
        seconds['total'] = time.perf_counter() - clock
        self.last_seconds, self.last_gpu, self.last_scene = seconds, gpu, scene
        return accepted, scene

    def _support_region_plain(self, scene, intrinsics):
        """Predicate on part centres: True over a visible support (None: no restriction)."""
        if scene is None or not self.config['require_support']:
            return None
        return support_footprint(scene, intrinsics)


    def _detect_box_plain(self, depth, intrinsics):
        """Bin boundary from the floor-based detector (box_boundary.detect_box)."""
        from .box_boundary import detect_box
        return detect_box(depth, intrinsics, self.config)

    def resolve_candidates(self, candidates, intrinsics, scene=None):
        """Class competition: the best-supported explanation of a surface wins.

        Also removes interpenetrating detections across classes, centres outside the ROI and, with
        require_support, parts not over a visible support (support_footprint).
        """
        templates = {t.class_id: t for t, _ in self.classes}
        candidates = [d for d in candidates if centre_in_roi(
            d.pose, templates[d.class_id].bbox_center, intrinsics, self.config['roi'])]
        inside = self._support_region(scene, intrinsics)
        if inside is not None:
            candidates = [d for d in candidates
                          if inside(d.pose[:3, :3] @ templates[d.class_id].bbox_center + d.pose[:3, 3])]
        accepted = suppress_duplicates(candidates, self.config['class_overlap'],
                                       key=lambda d: np.sqrt(d.score) * len(d.support),
                                       points=lambda d: d.support)
        return suppress_interpenetrating(accepted, self.surfaces, templates, self.config['interpenetration'],
                                         .002)

    def _detect_box(self, depth, intrinsics):
        """Bin boundary of this frame: detect_bin (also from walls) or detect_box."""
        if not self.config['box_from_walls']:
            return self._detect_box_plain(depth, intrinsics)
        from .box_boundary import detect_bin
        return detect_bin(depth, intrinsics, self.config)

    def _annotate(self, scene, depth, intrinsics):
        """Attach the unmasked depth and the visible wall planes to the scene for the wall checks."""
        # The depth before the bin mask, for max_buried: the mask removes the very wall a fit is
        # pushed into, and its hidden points would read as missing.
        if any(own.get('max_buried') is not None for _, own in self.classes):
            scene.raw_depth = np.asarray(depth, np.float32)
        # The bin walls seen in this frame (large steep planes), for max_on_wall.
        from .box_boundary import wall_candidates
        scene.wall_planes = []
        if any(own.get('max_on_wall') is not None for _, own in self.classes):
            floor = getattr(scene.box_boundary, 'floor', None)
            up = None if floor is None else np.asarray(floor[0], float)
            candidates = wall_candidates(depth, intrinsics, self.config, up)[0]
            scene.wall_planes = [(n, d) for n, d, _, _ in candidates or []]
            # Also the walls of the found bin: its constraints are the inner wall faces.
            if scene.box_boundary is not None and scene.box_boundary.active:
                scene.wall_planes += [(np.asarray(n, float), float(d)) for n, d in scene.box_boundary.constraints]

    def _support_region(self, scene, intrinsics):
        """Support predicate for part centres; None inside a bin closed on at least three sides."""
        # Inside a found bin the parts lie on its floor or on each other, so the bin is the support
        # (detect() keeps only parts inside it); the visible floor alone is too small a support
        # region in a full bin.
        boundary = getattr(scene, 'box_boundary', None)
        # Only a bin closed on at least three sides: through an open side lies the next bin.
        if self.config['support_from_box'] and boundary is not None and len(boundary.constraints) >= 3:
            return None
        return self._support_region_plain(scene, intrinsics)
