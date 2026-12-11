"""Symbolic predicates that describe how parts lie inside a bin.

All geometry is evaluated in the bin frame: origin at the centre of the inner floor, z up,
x and y along the bin walls. Part poses use the part frame of the template, where a part
resting on a flat surface has zero roll, pitch and yaw.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.spatial import cKDTree

from .knowledge_base import Fact


@dataclass
class BinGeometry:
    """Inner shape of a bin with walls that open linearly from the floor to the rim."""
    name: str
    pose: np.ndarray                 # 4x4 map_T_bin
    floor_half: tuple                # inner half sizes (x, y) at the floor [m]
    rim_half: tuple                  # inner half sizes (x, y) at the rim [m]
    height: float                    # wall height above the inner floor [m]

    def half_extent(self, z):
        """Inner half sizes (x, y) at height z above the floor."""
        s = np.clip(np.asarray(z, dtype=float) / max(self.height, 1e-6), 0.0, 1.0)
        fx, fy = self.floor_half
        rx, ry = self.rim_half
        return fx + (rx - fx) * s, fy + (ry - fy) * s


@dataclass
class PartObservation:
    """A tracked part as seen by the perception."""
    name: str
    pose: np.ndarray                 # 4x4 map_T_part
    visible_fraction: float = 1.0
    hits: int = 0
    position_sigma: float = 0.0


@dataclass
class PredicateParams:
    corner_distance: float = 0.06    # inCorner: closer than this to two adjacent walls [m]
    wall_distance: float = 0.04      # nearWall: closer than this to one wall [m]
    middle_ratio: float = 0.35       # inMiddle: centre within this fraction of the half floor
    floor_distance: float = 0.01     # onFloor: lowest point at most this high [m]
    top_tolerance: float = 0.005     # topMost: parts whose top is this close to the highest one [m]
    flat_deg: float = 20.0           # flat below this tilt, tilted up to on_side_deg
    on_side_deg: float = 60.0        # onSide above this tilt
    touch_distance: float = 0.01     # touching: surfaces closer than this [m]
    obstruction_overlap: float = 0.2     # obstructedBy: footprint share covered by all parts above
    occluded_overlap: float = 0.1        # the same for a part that is mostly hidden from the camera
    occluded_fraction: float = 0.5       # occluded: less of the template visible than this
    stable_hits: int = 3                 # stableTrack: detections needed
    stable_sigma: float = 0.01           # stableTrack: largest position standard deviation [m]
    cell: float = 0.005                  # grid cell of the footprint comparison [m]
    rim_margin: float = 0.01             # inBin: tolerance around the rim footprint [m]


@dataclass
class _Part:
    obs: PartObservation
    centre: np.ndarray
    rotation: np.ndarray
    points: np.ndarray
    tilt_deg: float = 0.0
    tree: cKDTree = field(default=None, repr=False)


def _to_bin(geometry, observation, model_points):
    bin_T_part = np.linalg.inv(geometry.pose) @ observation.pose
    points = model_points @ bin_T_part[:3, :3].T + bin_T_part[:3, 3]
    tilt = np.degrees(np.arccos(np.clip(bin_T_part[2, 2], -1.0, 1.0)))
    return _Part(observation, bin_T_part[:3, 3].copy(), bin_T_part[:3, :3], points, tilt)


def _inside(geometry, part, margin):
    x, y, z = part.centre
    hx, hy = geometry.rim_half
    return abs(x) <= hx + margin and abs(y) <= hy + margin and -0.03 <= z <= geometry.height + 0.05


def _footprint(points, cell, top):
    """Highest (top=True) or lowest point of each occupied grid cell, keyed by cell index."""
    keys = np.floor(points[:, :2] / cell).astype(np.int64)
    result = {}
    for key, z in zip(map(tuple, keys), points[:, 2]):
        current = result.get(key)
        if current is None or (z > current if top else z < current):
            result[key] = z
    return result


def bin_predicates(geometry, observations, model_points, params=PredicateParams()):
    """Facts about a bin and the parts inside it.

    geometry: BinGeometry of the observed bin.
    observations: list of PartObservation.
    model_points: (N, 3) template surface points in the part frame, a few hundred are enough.
    Returns a list of Fact.
    """
    b = geometry.name
    parts = [_to_bin(geometry, o, model_points) for o in observations]
    parts = [p for p in parts if _inside(geometry, p, params.rim_margin)]
    facts = [Fact.unary('inspected', b), Fact.unary('alucastCount', b, len(parts))]
    if not parts:
        return facts

    tops = np.array([p.points[:, 2].max() for p in parts])
    for p in parts:
        p.tree = cKDTree(p.points)

    for i, p in enumerate(parts):
        n = p.obs.name
        facts.append(Fact.unary('inBin', n, b))

        hx, hy = geometry.half_extent(p.points[:, 2])
        to_x_wall = float(np.min(hx - np.abs(p.points[:, 0])))
        to_y_wall = float(np.min(hy - np.abs(p.points[:, 1])))
        if to_x_wall < params.corner_distance and to_y_wall < params.corner_distance:
            facts.append(Fact.unary('inCorner', n, b))
        elif min(to_x_wall, to_y_wall) < params.wall_distance:
            facts.append(Fact.unary('nearWall', n, b))
        fx, fy = geometry.floor_half
        if max(abs(p.centre[0]) / fx, abs(p.centre[1]) / fy) < params.middle_ratio:
            facts.append(Fact.unary('inMiddle', n, b))
        if p.points[:, 2].min() <= params.floor_distance:
            facts.append(Fact.unary('onFloor', n, b))
        if tops[i] >= tops.max() - params.top_tolerance:
            facts.append(Fact.unary('topMost', n, b))

        if p.tilt_deg < params.flat_deg:
            facts.append(Fact.unary('flat', n))
        elif p.tilt_deg < params.on_side_deg:
            facts.append(Fact.unary('tilted', n))
        else:
            facts.append(Fact.unary('onSide', n))

        occluded = p.obs.visible_fraction < params.occluded_fraction
        if occluded:
            facts.append(Fact.unary('occluded', n))
        if p.obs.hits >= params.stable_hits and p.obs.position_sigma < params.stable_sigma:
            facts.append(Fact.unary('stableTrack', n))

        # A hidden part is checked against a smaller covered share: whatever covers it is a likely
        # reason for the occlusion. A covering part that was not detected adds no fact.
        overlap_needed = params.occluded_overlap if occluded else params.obstruction_overlap
        own_top = _footprint(p.points, params.cell, top=True)
        covered = {}                 # part above p -> footprint cells of p that it covers
        for q in parts:
            if q is p:
                continue
            if p.tree.query(q.points, k=1, distance_upper_bound=params.touch_distance)[0].min() < params.touch_distance:
                facts.append(Fact.binary('touching', n, q.obs.name))
            if q.centre[2] <= p.centre[2]:
                continue
            other_bottom = _footprint(q.points, params.cell, top=False)
            covered[q.obs.name] = {key for key, z in own_top.items()
                                   if key in other_bottom and other_bottom[key] > z - params.cell}
        # Several parts can cover p together: the one that covers most is reported as an obstruction
        # and left out, until the remaining ones cover less than the allowed share.
        while covered and len(set().union(*covered.values())) / len(own_top) >= overlap_needed:
            largest = max(covered, key=lambda name: len(covered[name]))
            facts.append(Fact.binary('obstructedBy', n, largest))
            del covered[largest]
    return facts
