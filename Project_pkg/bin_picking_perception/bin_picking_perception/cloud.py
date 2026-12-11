"""Depth image to an oriented scene cloud: ROI, depth edges, validated support planes, clusters.

In a pile, the coplanar tops of touching parts can form a large connected "plane". Removing
it as a support would strip the parts of their upper surface, and correct poses would then
appear to sink below it. A real support is the farthest surface around it: nothing is visible
behind it within its footprint. A RANSAC plane is only accepted as a support when that holds
(support_planes); otherwise its points stay object points and the search continues.

The robust spread of the main support's inliers is stored as the depth noise of the frame
(scene.noise, metres), so acceptance thresholds can follow the sensor.
"""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import ConvexHull, Delaunay, cKDTree

from .camera import pixel_roi
from .template import pca_normals, voxel_representatives


@dataclass
class SceneCloud:
    """Scene points left after support removal, in the camera optical frame (metres)."""
    points: np.ndarray    # N x 3 optical frame, fine resolution
    normals: np.ndarray   # N x 3, oriented toward the camera
    pixels: np.ndarray    # N x 2 (row, col) pixel of each point
    planes: list          # removed support planes as (normal, offset) with n.p + d = 0
    labels: np.ndarray = None  # Euclidean cluster label of each point
    index: np.ndarray = None   # position of each point in the voxel-thinned depth cloud
    plane_points: list = None  # coarse points of each plane, where the plane actually is


def depth_edges(depth, jump):
    """Mask of valid pixels next to a depth jump larger than jump (metres) or an invalid neighbour."""
    valid = np.isfinite(depth)
    filled = np.where(valid, depth, np.inf)
    edge = ~valid.copy()
    for axis in (0, 1):
        with np.errstate(invalid='ignore'):
            difference = np.abs(np.diff(filled, axis=axis))
        broken = ~(difference <= jump)
        if axis == 0:
            edge[:-1] |= broken
            edge[1:] |= broken
        else:
            edge[:, :-1] |= broken
            edge[:, 1:] |= broken
    return edge & valid


def fit_plane(points, normal_hint=None):
    """Least-squares plane (normal, offset) with n.p + d = 0, normal flipped toward normal_hint."""
    centre = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - centre, full_matrices=False)
    normal = vt[2]
    if normal_hint is not None and normal @ normal_hint < 0:
        normal = -normal
    return normal, -normal @ centre


def largest_patch(points, radius):
    """Size of the largest connected group of points (neighbours closer than radius)."""
    labels = euclidean_clusters(points, radius, 1)
    return int(np.bincount(labels).max()) if len(labels) else 0


def ransac_planes(points, threshold, min_inliers, max_planes, iterations=200, seed=0,
                  connect_radius=None):
    """Dominant RANSAC planes, largest first, as (normal, offset) oriented toward the camera.

    With connect_radius, a plane also needs min_inliers points in one connected patch. A
    support (bin floor, wall, table) is one surface around the objects on it, whereas the
    coplanar tops of separate parts are many small patches; treating those as a plane would
    cut every part and place it below the plane. Such sets are skipped (their points stay
    object points) and the search continues.
    """
    random = np.random.default_rng(seed)
    remaining = np.arange(len(points))
    planes = []
    for _ in range(2 * max_planes):
        if len(planes) >= max_planes:
            break
        if len(remaining) < max(3, min_inliers):
            break
        candidates = points[remaining]
        samples = random.integers(0, len(candidates), size=(iterations, 3))
        a, b, c = candidates[samples[:, 0]], candidates[samples[:, 1]], candidates[samples[:, 2]]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        good = lengths > 1e-9
        if not good.any():
            break
        normals, a = normals[good] / lengths[good, None], a[good]
        offsets = -np.einsum('nd,nd->n', normals, a)
        # Score hypotheses in chunks to bound memory on large clouds.
        best, best_count = None, 0
        for start in range(0, len(normals), 50):
            distance = np.abs(candidates @ normals[start:start + 50].T + offsets[start:start + 50])
            counts = (distance < threshold).sum(axis=0)
            index = int(np.argmax(counts))
            if counts[index] > best_count:
                best_count, best = counts[index], start + index
        if best_count < min_inliers:
            break
        inliers = np.abs(candidates @ normals[best] + offsets[best]) < threshold
        normal, offset = fit_plane(candidates[inliers], -candidates[inliers].mean(axis=0))
        inliers = np.abs(candidates @ normal + offset) < threshold
        if connect_radius is None or largest_patch(candidates[inliers], connect_radius) >= min_inliers:
            planes.append((normal, offset))
        remaining = remaining[~inliers]
    return planes


def in_large_patches(cloud, on, coarse, radius, min_points):
    """Mask of the points of `on` connected to a patch of at least min_points coarse points.

    A plane is infinite: extended across the image, a slightly tilted support plane also
    passes through the tops of parts elsewhere. Those small coplanar patches are object
    surface, so only the support's own large patches count.
    """
    on_coarse = coarse[on[coarse]]
    if len(on_coarse) == 0:
        return np.zeros(len(cloud), dtype=bool)
    labels = euclidean_clusters(cloud[on_coarse], radius, min_points)
    big = on_coarse[labels >= 0]
    result = np.zeros(len(cloud), dtype=bool)
    if len(big):
        members = np.nonzero(on)[0]
        distance, _ = cKDTree(cloud[big]).query(cloud[members], distance_upper_bound=radius)
        result[members[np.isfinite(distance)]] = True
    return result


def euclidean_clusters(points, radius, min_points):
    """Connected-component labels with neighbour radius (metres); -1 for clusters below min_points."""
    if len(points) == 0:
        return np.zeros(0, dtype=int)
    pairs = cKDTree(points).query_pairs(radius, output_type='ndarray')
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])),
                       shape=(len(points), len(points)))
    _, labels = connected_components(graph, directed=False)
    counts = np.bincount(labels)
    labels = labels.copy()
    labels[counts[labels] < min_points] = -1
    return labels


def _empty(planes=()):
    """Empty SceneCloud that keeps the given planes."""
    return SceneCloud(np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 2), int), list(planes),
                      np.zeros(0, int), np.zeros(0, int))


def _normals(cloud, config):
    """PCA normals oriented toward the camera (optical origin); returns (normals, valid)."""
    normals, good = pca_normals(cloud, neighbours=24, radius=config['normal_radius'])
    normals[np.einsum('nd,nd->n', normals, cloud) > 0] *= -1
    return normals, good


def _clustered(cloud, normals, pixels, index, planes, config):
    """SceneCloud of the points that belong to clusters of at least cluster_min_points."""
    labels = euclidean_clusters(cloud, config['cluster_radius'], config['cluster_min_points'])
    keep = labels >= 0
    return SceneCloud(cloud[keep], normals[keep], pixels[keep], planes, labels[keep], index[keep])


def plane_extent(points, percentile=2.):
    """Largest in-plane extent (metres) of a set of coplanar points, ignoring outliers by percentile."""
    if len(points) < 3:
        return 0.
    sample = points[::max(1, len(points) // 5000)]
    centred = sample - sample.mean(axis=0)
    _, _, vt = np.linalg.svd(centred, full_matrices=False)
    spans = [np.subtract(*np.percentile(centred @ axis, [100 - percentile, percentile]))
             for axis in vt[:2]]
    return float(max(spans))


def small_planes_kept(scene, max_extent, config):
    """Return the scene with the points of planes no larger than max_extent put back.

    A support (bin floor, wall, table) is larger than any face of the object, so it stays
    removed while the object's own flat faces return. Requires scene_cloud(keep_planes=True);
    results are cached per max_extent.
    """
    cache = scene.__dict__.setdefault('_kept', {})
    if max_extent not in cache:
        full = scene.full
        small = np.array([e <= max_extent for e in scene.plane_extents] + [True])
        keep = small[scene.plane_of]  # plane_of == -1 selects the trailing True (points not on any plane)
        if keep.any():
            cloud = _clustered(full.points[keep], full.normals[keep], full.pixels[keep],
                               full.index[keep], scene.planes, config)
        else:
            cloud = _empty(scene.planes)
        cloud.plane_points = scene.plane_points
        cache[max_extent] = cloud
    return cache[max_extent]


# Default parameters of the "nothing visible behind the support" test (metres, fraction).
SUPPORT_DEFAULTS = dict(support_behind_margin=.005, support_footprint=.02, support_behind_fraction=.03)


def support_planes(points, threshold, min_inliers, max_planes, iterations=200, seed=0,
                   connect_radius=None, behind_margin=.005, footprint=.02, behind_fraction=.03):
    """ransac_planes variant that keeps only planes with nothing visible behind them.

    Returns (planes, rejected, noise): planes as (normal, offset) oriented toward the camera,
    the number of rejected candidate planes, and the robust residual spread (sigma, metres)
    of the largest support, or None.
    """
    random = np.random.default_rng(seed)
    remaining = np.arange(len(points))
    tree = cKDTree(points) if len(points) else None
    planes, rejected, noise = [], 0, None
    margin = max(behind_margin, 3 * threshold)
    for _ in range(3 * max_planes):
        if len(planes) >= max_planes or len(remaining) < max(3, min_inliers):
            break
        candidates = points[remaining]
        samples = random.integers(0, len(candidates), size=(iterations, 3))
        a, b, c = candidates[samples[:, 0]], candidates[samples[:, 1]], candidates[samples[:, 2]]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        good = lengths > 1e-9
        if not good.any():
            break
        normals, a = normals[good] / lengths[good, None], a[good]
        offsets = -np.einsum('nd,nd->n', normals, a)
        best, best_count = None, 0
        for start in range(0, len(normals), 50):
            distance = np.abs(candidates @ normals[start:start + 50].T + offsets[start:start + 50])
            counts = (distance < threshold).sum(axis=0)
            index = int(np.argmax(counts))
            if counts[index] > best_count:
                best_count, best = counts[index], start + index
        if best_count < min_inliers:
            break
        inliers = np.abs(candidates @ normals[best] + offsets[best]) < threshold
        normal, offset = fit_plane(candidates[inliers], -candidates[inliers].mean(axis=0))
        inliers = np.abs(candidates @ normal + offset) < threshold
        remaining_after = remaining[~inliers]
        if connect_radius is not None and largest_patch(candidates[inliers], connect_radius) < min_inliers:
            remaining = remaining_after
            continue
        # Points of the whole cloud near the plane inliers that lie clearly behind the plane.
        on = candidates[inliers]
        near = np.zeros(len(points), dtype=bool)
        for hits in tree.query_ball_point(on[::max(1, len(on) // 400)], footprint):
            near[hits] = True
        behind = near & (points @ normal + offset < -margin)
        if behind.sum() > max(30, behind_fraction * len(on)):
            rejected += 1
            remaining = remaining_after
            continue
        if noise is None:
            residual = on @ normal + offset
            noise = float(1.4826 * np.median(np.abs(residual - np.median(residual))))
        planes.append((normal, offset))
        remaining = remaining_after
    return planes, rejected, noise


def footprint(points, intrinsics, min_points=200):
    """Image region over a support: Delaunay of the convex hull of its projected points, or None."""
    if points is None or len(points) < min_points:
        return None
    uv = intrinsics.project(points)
    try:
        return Delaunay(uv[ConvexHull(uv).vertices])
    except Exception:   # degenerate (collinear) footprint
        return None


def inside_footprint(hull, intrinsics, point):
    """True if the optical-frame point projects inside the footprint hull."""
    return hull is not None and hull.find_simplex(intrinsics.project([point]))[0] >= 0


def support_groups(planes, points, angle_deg=6., offset=.006, touch=.02):
    """Group index of each support: nearly coplanar supports whose points touch form one surface.

    A slightly curved floor is fitted as several tilted planes, each smaller than a large flat
    part; taken one by one they would look like faces of that part.
    """
    group = list(range(len(planes)))

    def root(i):
        while group[i] != i:
            i = group[i]
        return i
    trees = [cKDTree(p) if len(p) else None for p in points]
    cosine = np.cos(np.radians(angle_deg))
    for i in range(len(planes)):
        for j in range(i + 1, len(planes)):
            (ni, di), (nj, dj) = planes[i], planes[j]
            if ni @ nj < cosine or abs(di - dj) > offset or trees[i] is None or trees[j] is None:
                continue
            if np.isfinite(trees[i].query(points[j], distance_upper_bound=touch)[0]).any():
                group[root(j)] = root(i)
    return [root(i) for i in range(len(planes))]


def scene_cloud(depth, intrinsics, config, keep_planes=False):
    """Oriented points of everything that is not a validated support plane.

    depth is an H x W float image of optical Z in metres (NaN = invalid); intrinsics is a
    camera.Intrinsics. config keys: roi (row0, row1, col0, col1, pixels or fractions) or None,
    min_z, max_z, edge_jump, point_voxel, normal_radius, plane_threshold, plane_min_points,
    max_planes, plane_connect_radius, cluster_radius, cluster_min_points and the
    SUPPORT_DEFAULTS keys.

    keep_planes also keeps every oriented point with the plane it lies on (scene.full), so
    small_planes_kept() can return the faces of large flat objects. Also sets scene.noise,
    scene.rejected_planes and scene.footprints. All clouds index into the same voxel-thinned
    cloud through .index.
    """
    depth = np.asarray(depth, dtype=np.float32)
    settings = dict(SUPPORT_DEFAULTS)
    settings.update({k: v for k, v in config.items() if k in SUPPORT_DEFAULTS and v is not None})
    mask = np.isfinite(depth) & (depth >= config['min_z']) & (depth <= config['max_z'])
    roi = pixel_roi(config.get('roi'), depth.shape[1], depth.shape[0])
    if roi:
        row0, row1, col0, col1 = roi
        window = np.zeros_like(mask)
        window[max(0, row0):row1, max(0, col0):col1] = True
        mask &= window
    points = intrinsics.backproject(depth)
    rows, cols = np.nonzero(mask)
    cloud = points[rows, cols].astype(float)
    pixels = np.stack([rows, cols], axis=1)
    edges = depth_edges(depth, config['edge_jump'])[rows, cols]
    if len(cloud) == 0:
        scene = _empty()
        scene.noise, scene.rejected_planes, scene.footprints = None, 0, []
        if keep_planes:
            scene.full, scene.plane_of, scene.plane_extents = _empty(), np.zeros(0, int), []
        return scene

    keep = voxel_representatives(cloud, config['point_voxel'])
    cloud, pixels, edges = cloud[keep], pixels[keep], edges[keep]
    index = np.arange(len(cloud))

    coarse = voxel_representatives(cloud, 4 * config['point_voxel'])
    planes, rejected, noise = support_planes(
        cloud[coarse], config['plane_threshold'], config['plane_min_points'], config['max_planes'],
        connect_radius=config.get('plane_connect_radius'),
        behind_margin=settings['support_behind_margin'], footprint=settings['support_footprint'],
        behind_fraction=settings['support_behind_fraction'])
    plane_of = np.full(len(cloud), -1)
    for number, (normal, offset) in enumerate(planes):
        on = (plane_of < 0) & (np.abs(cloud @ normal + offset) < config['plane_threshold'])
        if config.get('plane_connect_radius'):
            on = in_large_patches(cloud, on, coarse, config['plane_connect_radius'],
                                  config['plane_min_points'])
        plane_of[on] = number
    plane_points = [cloud[coarse][plane_of[coarse] == n] for n in range(len(planes))]

    off = plane_of < 0
    normals, good = np.zeros_like(cloud), np.ones(len(cloud), dtype=bool)
    if off.any():
        normals[off], good[off] = _normals(cloud[off], config)
        keep = off & good & ~edges
        scene = _clustered(cloud[keep], normals[keep], pixels[keep], index[keep], planes, config)
    else:
        scene = _empty(planes)
    scene.plane_points = plane_points
    scene.footprints = [footprint(points, intrinsics) for points in plane_points]
    scene.noise, scene.rejected_planes = noise, rejected
    if keep_planes:
        for number, (normal, _) in enumerate(planes):
            normals[plane_of == number] = normal
        keep = good & ~edges
        scene.full = SceneCloud(cloud[keep], normals[keep], pixels[keep], planes, None, index[keep])
        scene.plane_of = plane_of[keep]
        # The extent of a support is that of the whole surface it belongs to (support_groups).
        groups = support_groups(planes, plane_points)
        scene.plane_extents = [plane_extent(cloud[np.isin(plane_of, [m for m, g in enumerate(groups) if g == groups[n]])])
                               for n in range(len(planes))]
    return scene
