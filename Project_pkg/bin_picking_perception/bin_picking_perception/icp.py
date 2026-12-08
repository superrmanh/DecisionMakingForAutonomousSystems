"""Robust point-to-plane ICP restricted to the model points the camera can see."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from . import native
from .camera import rotation_about


@dataclass
class IcpResult:
    """Result of one ICP refinement (pose is model -> optical frame, 4 x 4)."""
    pose: np.ndarray
    fitness: float        # fraction of visible model points with a scene match
    # rmse: RMS distance (metres) of the matched points; visible: number of visible model points
    rmse: float
    visible: int
    inliers: np.ndarray   # scene indices matched by supported model points


def visible_model_points(pose, points, normals, intrinsics=None, tolerance=.002, pixel_block=2):
    """Indices of model points that face the camera and are not self-occluded.

    The camera sits at the origin of the scene frame (optical frame). With intrinsics, points
    are also required to project inside the image and lie within tolerance (metres) of the
    nearest surface in their pixel_block x pixel_block cell.
    """
    if native.LIB is not None:
        return native.visible(pose, points, normals, intrinsics, tolerance, pixel_block)
    world = points @ pose[:3, :3].T + pose[:3, 3]
    world_normals = normals @ pose[:3, :3].T
    facing = np.einsum('nd,nd->n', world_normals, world) < 0
    candidates = np.nonzero(facing & (world[:, 2] > 1e-3))[0]
    if intrinsics is None or len(candidates) == 0:
        return candidates
    uv = intrinsics.project(world[candidates])
    inside = ((uv[:, 0] >= 0) & (uv[:, 0] < intrinsics.width) &
              (uv[:, 1] >= 0) & (uv[:, 1] < intrinsics.height))
    candidates, uv = candidates[inside], uv[inside]
    cells = np.floor(uv / pixel_block).astype(np.int64)
    shape = (intrinsics.width // pixel_block + 1, intrinsics.height // pixel_block + 1)
    front = np.full(shape, np.inf)
    depth = world[candidates, 2]
    np.minimum.at(front, (cells[:, 0], cells[:, 1]), depth)
    return candidates[depth <= front[cells[:, 0], cells[:, 1]] + tolerance]


def point_to_plane_icp_batch(poses, model_points, model_normals, scene_points, scene_normals,
                             intrinsics=None, distances=(.006, .003, .0015), iterations=12,
                             symmetry_axis=None, tree=None):
    """point_to_plane_icp from several starting poses (run in parallel by the native kernel)."""
    if native.LIB is not None and len(scene_points) and len(poses):
        return [IcpResult(*r) for r in native.icp_batch(
            poses, model_points, model_normals, scene_points, scene_normals, intrinsics, distances,
            iterations, symmetry_axis)]
    return [point_to_plane_icp(pose, model_points, model_normals, scene_points, scene_normals,
                               intrinsics, distances, iterations, symmetry_axis, tree) for pose in poses]


def point_to_plane_icp(pose, model_points, model_normals, scene_points, scene_normals,
                       intrinsics=None, distances=(.006, .003, .0015), iterations=12,
                       symmetry_axis=None, tree=None):
    """Refine a model -> scene pose with robust point-to-plane ICP; returns an IcpResult.

    distances are the successive correspondence limits (metres), each run for up to
    `iterations` Gauss-Newton steps. Rotation about symmetry_axis (model frame) is damped.
    """
    pose = pose.copy()
    if len(scene_points) == 0:
        return IcpResult(pose, 0., np.inf, 0, np.zeros(0, int))
    if native.LIB is not None:
        return IcpResult(*native.icp(pose, model_points, model_normals, scene_points, scene_normals,
                                     intrinsics, distances, iterations, symmetry_axis))
    tree = tree or cKDTree(scene_points)
    for limit in distances:
        for _ in range(iterations):
            visible = visible_model_points(pose, model_points, model_normals, intrinsics)
            if len(visible) < 6:
                return IcpResult(pose, 0., np.inf, len(visible), np.zeros(0, int))
            moved = model_points[visible] @ pose[:3, :3].T + pose[:3, 3]
            distance, match = tree.query(moved, distance_upper_bound=limit)
            ok = np.isfinite(distance)
            if ok.sum() < 6:
                break
            source, target, normal = moved[ok], scene_points[match[ok]], scene_normals[match[ok]]
            residual = np.einsum('nd,nd->n', source - target, normal)
            scale = limit / 3
            weight = np.where(np.abs(residual) <= scale, 1., scale / np.maximum(np.abs(residual), 1e-12))
            jacobian = np.hstack([np.cross(source, normal), normal])
            hessian = jacobian.T @ (jacobian * weight[:, None])
            gradient = jacobian.T @ (weight * residual)
            damping = 1e-6 * np.trace(hessian) / 6 + 1e-12
            hessian += damping * np.eye(6)
            if symmetry_axis is not None:
                # Spin about the symmetry axis is unconstrained; penalise it to keep it fixed.
                axis = pose[:3, :3] @ symmetry_axis
                hessian[:3, :3] += 1e3 * np.trace(hessian) * np.outer(axis, axis)
            step = -np.linalg.solve(hessian, gradient)
            angle = np.linalg.norm(step[:3])
            update = np.eye(4)
            if angle > 1e-12:
                update[:3, :3] = rotation_about(step[:3] / angle, angle)
            update[:3, 3] = step[3:]
            pose = update @ pose
            if angle < 1e-5 and np.linalg.norm(step[3:]) < 1e-6:
                break

    visible = visible_model_points(pose, model_points, model_normals, intrinsics)
    moved = model_points[visible] @ pose[:3, :3].T + pose[:3, 3]
    limit = distances[-1]
    distance, match = tree.query(moved, distance_upper_bound=limit)
    ok = np.isfinite(distance)
    fitness = float(ok.mean()) if len(visible) else 0.
    rmse = float(np.sqrt(np.mean(distance[ok] ** 2))) if ok.any() else np.inf
    return IcpResult(pose, fitness, rmse, len(visible), np.unique(match[ok]))
