"""ctypes bindings to optional compiled kernels, with NumPy fallbacks in the callers.

LIB holds the CPU kernels (nearest neighbours, visibility, depth check, ICP, PCA normals,
voxel subsampling, PPF voting); each wrapper mirrors the NumPy function it accelerates.
BATCH_LIB holds a batched ICP that runs on the GPU (single precision) when the library was
built with CUDA, a device is present and use_gpu is set, and on CPU threads otherwise.
Each handle is None when its library is not installed or when the environment switch read
in _load is '0'; callers then run the NumPy implementation.
"""
import ctypes
import os

import numpy as np

_d, _i64, _f32 = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int64), ctypes.POINTER(ctypes.c_float)


def _load():
    """Load the CPU kernel library and declare its signatures; None if unavailable."""
    if os.environ.get('BIN_PICKING_NATIVE', '1') == '0':
        return None
    try:
        from ament_index_python.packages import get_package_prefix
        lib = ctypes.CDLL(os.path.join(get_package_prefix('bin_picking_perception_native'),
                                       'lib', 'libbin_picking_perception_native.so'))
    except Exception:  # library not installed: callers use NumPy
        return None
    lib.wpn_cloud_create.restype = ctypes.c_void_p
    lib.wpn_cloud_create.argtypes = [_d, _d, ctypes.c_int64]
    lib.wpn_cloud_free.argtypes = [ctypes.c_void_p]
    lib.wpn_cloud_nearest.argtypes = [ctypes.c_void_p, _d, ctypes.c_int64, ctypes.c_double, _d, _i64]
    lib.wpn_visible.restype = ctypes.c_int64
    lib.wpn_visible.argtypes = [_d, _d, _d, ctypes.c_int64, _d, ctypes.c_double, ctypes.c_int, _i64]
    lib.wpn_depth_check.argtypes = [_d, _d, _d, ctypes.c_int64, _f32, ctypes.c_int64, ctypes.c_int64,
                                    _d, ctypes.c_double, _i64]
    lib.wpn_icp_batch.argtypes = [ctypes.c_void_p, _d, ctypes.c_int64, _d, _d, ctypes.c_int64, _d, _d,
                                  ctypes.c_int, ctypes.c_int, _d, _d, _d, _i64, _i64, _i64]
    lib.wpn_pca_normals.argtypes = [_d, ctypes.c_int64, _d, ctypes.c_int64, ctypes.c_int, ctypes.c_double,
                                    _d, ctypes.POINTER(ctypes.c_uint8)]
    lib.wpn_voxel_representatives.restype = ctypes.c_int64
    lib.wpn_voxel_representatives.argtypes = [_d, ctypes.c_int64, ctypes.c_double, _i64]
    lib.wpn_local_icp.restype = ctypes.c_int64
    lib.wpn_local_icp.argtypes = [ctypes.c_void_p, _d, _d, _d, ctypes.c_int64, _d, _d, _d, _d, ctypes.c_int,
                                  _d, _d, _i64, _i64]
    lib.wpn_ppf_vote.restype = ctypes.c_int64
    lib.wpn_ppf_vote.argtypes = [_d, _d, ctypes.c_int64, _i64, _i64, _d, ctypes.c_int64, _d, _d,
                                 ctypes.c_int64, ctypes.c_double, ctypes.c_double, ctypes.c_int,
                                 ctypes.c_double, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                 ctypes.c_uint64, _d, _d, ctypes.c_int64]
    return lib


LIB = _load()


def _array(values, dtype):
    return np.ascontiguousarray(values, dtype=dtype)


def _p(array):
    kind = {np.float64: _d, np.int64: _i64, np.float32: _f32}[array.dtype.type]
    return array.ctypes.data_as(kind)


def _intrinsics(intrinsics):
    if intrinsics is None:
        return None
    return _array([intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy,
                   intrinsics.width, intrinsics.height], np.float64)


class _Cloud:
    """Scene cloud copied to the native library together with its KD-tree; freed with this object."""

    def __init__(self, points, normals):
        self.points, self.normals = points, normals   # source arrays, used as identity keys of the cache
        p, n = _array(points, np.float64), _array(normals, np.float64)
        self.handle = LIB.wpn_cloud_create(_p(p), _p(n), len(p))

    def __del__(self):
        if getattr(self, 'handle', None) and LIB is not None:
            LIB.wpn_cloud_free(self.handle)
            self.handle = None


_clouds = []


def cloud_for(points, normals):
    """Return the native cloud built from these exact arrays, creating it if needed (cache of 4)."""
    for cloud in _clouds:
        if cloud.points is points and cloud.normals is normals:
            return cloud
    cloud = _Cloud(points, normals)
    _clouds.insert(0, cloud)
    del _clouds[4:]
    return cloud


def visible(pose, points, normals, intrinsics, tolerance, pixel_block):
    """Indices of model points visible from the camera at pose (native version of icp.visible_model_points)."""
    pose, points, normals = _array(pose, np.float64), _array(points, np.float64), _array(normals, np.float64)
    k = _intrinsics(intrinsics)
    out = np.empty(len(points), np.int64)
    count = LIB.wpn_visible(_p(pose), _p(points), _p(normals), len(points),
                            _p(k) if k is not None else None, tolerance, pixel_block, _p(out))
    return out[:count]


def depth_check(pose, points, normals, depth, intrinsics, tolerance):
    """Depth consistency counts of the posed model against a depth image (native verify.depth_check)."""
    pose, points, normals = _array(pose, np.float64), _array(points, np.float64), _array(normals, np.float64)
    depth = _array(depth, np.float32)
    counts = np.zeros(4, np.int64)
    LIB.wpn_depth_check(_p(pose), _p(points), _p(normals), len(points), _p(depth), depth.shape[0],
                        depth.shape[1], _p(_intrinsics(intrinsics)), tolerance, _p(counts))
    return [int(c) for c in counts]


def icp_batch(poses, model_points, model_normals, scene_points, scene_normals, intrinsics, distances,
              iterations, symmetry_axis):
    """Run ICP from several starting poses; returns [(pose, fitness, rmse, visible, inliers)]."""
    cloud = cloud_for(scene_points, scene_normals)
    poses = _array(np.reshape(poses, (-1, 4, 4)), np.float64).copy()
    n = len(poses)
    points, normals = _array(model_points, np.float64), _array(model_normals, np.float64)
    k = _intrinsics(intrinsics)
    limits = _array(distances, np.float64)
    axis = _array(symmetry_axis, np.float64) if symmetry_axis is not None else None
    fitness, rmse = np.empty(n), np.empty(n)
    visible, counts = np.empty(n, np.int64), np.empty(n, np.int64)
    inliers = np.empty((n, len(points)), np.int64)
    LIB.wpn_icp_batch(cloud.handle, _p(poses), n, _p(points), _p(normals), len(points),
                      _p(k) if k is not None else None, _p(limits), len(limits), iterations,
                      _p(axis) if axis is not None else None, _p(fitness), _p(rmse), _p(visible),
                      _p(inliers), _p(counts))
    return [(poses[i], float(fitness[i]), float(rmse[i]), int(visible[i]), inliers[i, :counts[i]].copy())
            for i in range(n)]


def icp(pose, *args):
    """ICP from a single starting pose; same arguments and result as icp_batch."""
    return icp_batch([pose], *args)[0]


def local_icp(pose, points, normals, cloud_points, cloud_normals, intrinsics, centre, symmetry_axis, limits):
    """Local ICP around a centre; returns (pose, fitness, rmse, visible_count, inliers)."""
    cloud = cloud_for(cloud_points, cloud_normals)
    pose = _array(pose, np.float64).copy()
    points, normals = _array(points, np.float64), _array(normals, np.float64)
    centre, limits = _array(centre, np.float64), _array(limits, np.float64)
    axis = _array(symmetry_axis, np.float64) if symmetry_axis is not None else None
    fitness, rmse, visible_count = ctypes.c_double(), ctypes.c_double(), ctypes.c_int64()
    inliers = np.empty(len(points), np.int64)
    count = LIB.wpn_local_icp(cloud.handle, _p(pose), _p(points), _p(normals), len(points),
                              _p(_intrinsics(intrinsics)), _p(centre), _p(axis) if axis is not None else None,
                              _p(limits), len(limits), ctypes.byref(fitness), ctypes.byref(rmse),
                              ctypes.byref(visible_count), _p(inliers))
    return pose, fitness.value, rmse.value, visible_count.value, inliers[:count].copy()


def pca_normals(points, query, neighbours, radius):
    """PCA normals of query points (or all points) from their neighbours; returns (normals, valid mask)."""
    points = _array(points, np.float64)
    query = points if query is None else _array(query, np.float64)
    normals = np.empty((len(query), 3))
    good = np.empty(len(query), np.uint8)
    LIB.wpn_pca_normals(_p(points), len(points), _p(query), len(query), neighbours,
                        radius if radius is not None else 0., _p(normals),
                        good.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
    return normals, good.astype(bool)


def voxel_representatives(points, voxel):
    """Indices of one representative point per voxel of the given size (metres)."""
    points = _array(points, np.float64)
    out = np.empty(len(points), np.int64)
    return out[:LIB.wpn_voxel_representatives(_p(points), len(points), voxel, _p(out))]


def ppf_vote(model, scene_points, scene_normals, reference_step, peaks_per_reference,
             max_pairs_per_reference, seed):
    """PPF voting of a scene against a PPFModel; returns (poses N x 4 x 4, votes N)."""
    points, normals = _array(scene_points, np.float64), _array(scene_normals, np.float64)
    if not hasattr(model, '_native_tables'):
        model._native_tables = (_array(model.table_keys, np.int64), _array(model.table_reference, np.int64),
                                _array(model.table_alpha, np.float64), _array(model.points, np.float64),
                                _array(model.rotations, np.float64))
    keys, reference, alpha, model_points, rotations = model._native_tables
    step = max(1, reference_step)
    capacity = (len(points) // step + 1) * max(1, peaks_per_reference)
    poses, votes = np.empty((capacity, 4, 4)), np.empty(capacity)
    count = LIB.wpn_ppf_vote(_p(points), _p(normals), len(points), _p(keys), _p(reference), _p(alpha),
                             len(keys), _p(model_points), _p(rotations), len(model_points),
                             model.distance_step, model.angle_step, model.alpha_bins, model.max_distance,
                             step, peaks_per_reference, max_pairs_per_reference or 0, seed,
                             _p(poses), _p(votes), capacity)
    return poses[:count], votes[:count]


# Batched ICP library (optional GPU support).

def _load_batch():
    """Load the batched ICP library and declare its signatures; None if unavailable."""
    if os.environ.get('BIN_PICKING_NATIVE', '1') == '0':
        return None
    try:
        from ament_index_python.packages import get_package_prefix
        lib = ctypes.CDLL(os.path.join(get_package_prefix('bin_picking_perception_native'),
                                       'lib', 'libbin_picking_perception_enhanced.so'))
    except Exception:  # library not installed: callers fall back to icp_batch or NumPy
        return None
    lib.wpe_cloud_create.restype = ctypes.c_void_p
    lib.wpe_cloud_create.argtypes = [_d, _d, ctypes.c_int64]
    lib.wpe_cloud_free.argtypes = [ctypes.c_void_p]
    lib.wpe_gpu_available.restype = ctypes.c_int
    lib.wpe_icp_batch.restype = ctypes.c_int
    lib.wpe_icp_batch.argtypes = [ctypes.c_void_p, _d, ctypes.c_int64, _d, _d, ctypes.c_int64, _d, _d,
                                  ctypes.c_int, ctypes.c_int, _d, ctypes.c_int, _d, _d, _i64, _i64, _i64]
    return lib


BATCH_LIB = _load_batch()


def gpu_available():
    """True when the batched ICP library is loaded and reports a usable GPU."""
    return BATCH_LIB is not None and BATCH_LIB.wpe_gpu_available() == 1


class _BatchCloud:
    """Scene cloud copied to the batched ICP library; freed with this object."""
    def __init__(self, points, normals):
        self.points, self.normals = points, normals   # source arrays, used as identity keys of the cache
        p, n = _array(points, np.float64), _array(normals, np.float64)
        self.handle = BATCH_LIB.wpe_cloud_create(_p(p), _p(n), len(p))

    def __del__(self):
        if getattr(self, 'handle', None) and BATCH_LIB is not None:
            BATCH_LIB.wpe_cloud_free(self.handle)
            self.handle = None


_batch_clouds = []


def _batch_cloud_for(points, normals):
    """Return the batched-library cloud built from these exact arrays (cache of 4)."""
    for cloud in _batch_clouds:
        if cloud.points is points and cloud.normals is normals:
            return cloud
    cloud = _BatchCloud(points, normals)
    _batch_clouds.insert(0, cloud)
    del _batch_clouds[4:]
    return cloud


def icp_batch_fast(poses, model_points, model_normals, scene_points, scene_normals, intrinsics,
                   distances, iterations, symmetry_axis, use_gpu=True):
    """Batched ICP; returns ([(pose, fitness, rmse, visible, inliers)], whether the GPU was used)."""
    cloud = _batch_cloud_for(scene_points, scene_normals)
    poses = _array(np.reshape(poses, (-1, 4, 4)), np.float64).copy()
    n = len(poses)
    points, normals = _array(model_points, np.float64), _array(model_normals, np.float64)
    k = _intrinsics(intrinsics)
    limits = _array(distances, np.float64)
    axis = _array(symmetry_axis, np.float64) if symmetry_axis is not None else None
    fitness, rmse = np.empty(n), np.empty(n)
    visible, counts = np.empty(n, np.int64), np.empty(n, np.int64)
    inliers = np.empty((n, len(points)), np.int64)
    used_gpu = BATCH_LIB.wpe_icp_batch(cloud.handle, _p(poses), n, _p(points), _p(normals), len(points),
                                 _p(k) if k is not None else None, _p(limits), len(limits), iterations,
                                 _p(axis) if axis is not None else None, int(bool(use_gpu)), _p(fitness),
                                 _p(rmse), _p(visible), _p(inliers), _p(counts))
    return ([(poses[i], float(fitness[i]), float(rmse[i]), int(visible[i]), inliers[i, :counts[i]].copy())
             for i in range(n)], bool(used_gpu))
