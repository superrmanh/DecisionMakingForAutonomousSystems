"""Hypothesis checks against the raw depth image and duplicate suppression."""
from dataclasses import dataclass

import numpy as np

from . import native
from .icp import visible_model_points


@dataclass
class DepthCheck:
    """Per-point outcome of comparing a posed model with the measured depth."""
    supported: int     # model points where the measured depth agrees
    violated: int      # measured depth lies behind the model: free space seen through it
    occluded: int      # something is in front of the model
    missing: int       # no measurement (stereo shadow, out of range)

    @property
    def violation_ratio(self):
        """violated / (supported + violated); 1 when nothing could be judged."""
        judged = self.supported + self.violated
        return self.violated / judged if judged else 1.

    @property
    def support_ratio(self):
        """supported / all visible model points; 0 when there are none."""
        total = self.supported + self.violated + self.occluded + self.missing
        return self.supported / total if total else 0.


def depth_check(pose, model_points, model_normals, depth, intrinsics, tolerance=.003):
    """Compare the visible model surface with the measured depth (metres), pixel by pixel."""
    if native.LIB is not None:
        return DepthCheck(*native.depth_check(pose, model_points, model_normals, depth, intrinsics, tolerance))
    visible = visible_model_points(pose, model_points, model_normals, intrinsics)
    moved = model_points[visible] @ pose[:3, :3].T + pose[:3, 3]
    uv = np.round(intrinsics.project(moved)).astype(np.int64)
    inside = ((uv[:, 0] >= 0) & (uv[:, 0] < depth.shape[1]) &
              (uv[:, 1] >= 0) & (uv[:, 1] < depth.shape[0]))
    measured = np.full(len(moved), np.nan)
    measured[inside] = depth[uv[inside, 1], uv[inside, 0]]
    difference = measured - moved[:, 2]
    valid = np.isfinite(difference)
    return DepthCheck(int((valid & (np.abs(difference) <= tolerance)).sum()),
                      int((valid & (difference > tolerance)).sum()),
                      int((valid & (difference < -tolerance)).sum()),
                      int((~valid).sum()))


def below_support_planes(pose, model_points, planes, tolerance):
    """Largest fraction of model points lying more than tolerance (metres) beyond a support plane.

    Planes are oriented toward the camera, so the far side is inside the support.
    """
    if not planes:
        return 0.
    moved = model_points @ pose[:3, :3].T + pose[:3, 3]
    worst = 0.
    for normal, offset in planes:
        worst = max(worst, float(np.mean(moved @ normal + offset < -tolerance)))
    return worst


def suppress_duplicates(candidates, overlap_limit=.5, key=None, points=None):
    """Greedy point ownership: keep the best candidates first and drop those whose
    scene inliers are mostly claimed by an already accepted detection.

    key ranks candidates (default: score); points(candidate) gives the scene indices to
    compare (default: candidate.inliers).
    """
    claimed = set()
    accepted = []
    key = key or (lambda c: c.score)
    points = points or (lambda c: c.inliers)
    for candidate in sorted(candidates, key=lambda c: -key(c)):
        inliers = set(points(candidate).tolist())
        if not inliers:
            continue
        if len(inliers & claimed) / len(inliers) > overlap_limit:
            continue
        accepted.append(candidate)
        claimed |= inliers
    return accepted
