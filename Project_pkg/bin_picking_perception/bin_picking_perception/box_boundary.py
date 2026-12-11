"""Rectangular bin around the parts, found from its floor and the walls rising at its edge.

Floor-first search (detect_box / measure_box): the floor is the broad plane under the image
centre (or under the bin of the previous frame), and the bin is the connected floor region
there; the bin's own walls are what rises right at the edge of that region. Walls of
neighbouring boxes stand beyond these walls and never touch this floor, so they cannot be
taken for the bin's walls. A side whose wall is not seen (the floor runs out of the image)
does not restrict the search.

The bin is a volume between two contours: the bottom one, where each wall leaves the floor,
and the top one, the inner edge of each wall's rim. Each wall restricts with the plane
through its bottom and top edges (walls that open upward included), the floor from below,
and, once the rim is measured, a ceiling box_top_margin above the rim.

Wall-first search (measure_bin / detect_bin, which also run the floor-first search): in a
full bin the floor is hidden under the parts, but the walls stay in view as the large steep
planes around the parts. The wall-first search fits them and builds the same BoxGeometry:
- Steep planes (normal near horizontal) at least box_wall_min_length long and
  2 x box_wall_min_height high are wall candidates; the up direction is perpendicular to
  their horizontal lines (refined with them, starting from the previous box or the optical
  axis).
- Each side is the innermost candidate that reaches the rim height of the walls (the top of
  the steep planes seen around) or runs out of the image: part faces are lower, and the walls
  of a neighbouring bin stand beyond. The bin contains the image centre.
- The floor is placed under the lowest surface seen inside, and each wall's bottom and top
  contour where its plane crosses the floor and the rim height. A side whose wall is not seen
  ends where the walls along it end (a held wall), so a neighbouring bin is never searched.
The result with more walls wins (floor-first on ties, since it measures the floor itself).

Holding the bin over frames (BoxTracker): measured walls are smoothed; a wall that leaves the
view keeps its place relative to the walls still seen for box_hold_time; with camera poses
the previous bin moves with the camera.

Known bins: the bins in use have known sizes (BIN_MODELS, or box_model_names /
box_model_sizes). Every frame's box is compared with them side by side; a box no known bin
can be (a narrow strip between two parallel faces, a side longer than any bin) gives no
evidence. The evidence for each bin type accumulates over frames and, once one is probable
enough, the box is held to that size: its sizes are the model's, it is centred where the
walls seen put it, unseen sides are completed (held), and the floor lies the bin depth below
the rim when the floor is hidden. A box seen elsewhere replaces it only after several
consecutive frames there (the bin was moved). Options of MODEL_DEFAULTS, on by default:
- Repair (box_model_repair): a box too wide for every known bin along one axis, whose wall on
  one side is seen in the image while the other lies outside it (a plane extrapolated from
  beyond the image), keeps the seen wall and drops the other; each known bin then completes
  it to its own size from the seen wall and the best-fitting completion is kept (the dropped
  wall held, not measured).
- Evidence from one side (box_model_single_side): a frame with only one side fully measured
  (both its walls) is evidence when exactly one known bin fits that side; it may hold the box
  only while no bin is held yet. A side that several bins fit counts with weight
  box_model_single_side_weight (0 = ignored).
- Upright only (box_max_tilt): the bin always rests upright on its floor. With the camera
  pose of the frame, a box whose floor normal is more than box_max_tilt degrees from +z of
  the pose's parent frame is dropped (the held bin stays). Set 180 when that frame is not
  gravity-aligned; without a camera pose nothing is checked.

Box confidence: the probability of the most probable known bin type (BoxTracker.confidence(),
0..1). A box is held to a known bin (BoxBoundary.known) once that type is at least
min_box_confidence probable after box_model_lock_frames frames with evidence; only a held box
should be reported as the bin. A box below the gate still masks the detector's own search.
Once held, the box stays held when its confidence falls (hysteresis) until another known bin
reaches min_box_confidence, the bin is reset, or time goes back. The reported (type,
confidence) is the held bin and its probability, before that the most probable bin.
min_box_confidence 0 holds the box to its most probable bin after box_model_lock_frames
frames regardless of probability; 1 practically never holds it.
"""
from dataclasses import dataclass, field, replace
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull, QhullError

from .camera import pixel_roi
from .cloud import fit_plane


# Settings of the floor-first search and the bin mask (metres, degrees, pixels, seconds).
BOX_DEFAULTS = dict(box_boundary=True, box_stride=2, box_floor_threshold=0.006, box_floor_max_tilt=55.,
                    box_wall_min_height=0.02, box_wall_min_length=0.08, box_wall_search_px=12,
                    box_boundary_margin=0.003, box_floor_margin=0.01, box_top_margin=0.03,
                    box_hold_time=0.75, box_smoothing=0.5)

# Wall states in BoxGeometry.walls: measured in this frame, or held from earlier frames (0: no wall).
MEASURED, HELD = 1, 2
# Outward distance from the floor edge within which the wall face or rim must start.
WALL_REACH = 0.08
# Steepest outward lean of a wall from bottom to top contour (about 20 degrees).
MAX_DRAFT = 0.35
# Depth behind a candidate floor, at its edge, that shows it is a wall face and not a floor.
DROP = 0.03
# A wall's raised part is a ridge (its face, then its rim): anything that stays raised this far
# out from the floor edge is the top of a part lying in the bin, not a wall.
RIDGE = 0.065
# Raised surfaces at least this wide and flatter than PLATEAU_SLOPE are tops of parts in the
# bin: they join the floor pieces a large part splits. A rim is narrower, a wall face steeper.
PLATEAU_WIDTH, PLATEAU_SLOPE = 0.04, 0.6


@dataclass
class BoxBoundary:
    """Bin volume as half-spaces in the camera optical frame (metres), used to restrict the search."""
    constraints: list = field(default_factory=list)  # (normal, offset): inside where n.p + d >= margin
    # (2 x 3 points, 0 estimate / 1 measured / 2 held, 'bottom' or 'top' contour)
    segments: list = field(default_factory=list)
    status: str = 'no confident box walls'
    floor: tuple = None                               # (normal, offset): height above the bin floor
    floor_margin: float = 0.01
    ceiling: tuple = None                             # (normal, offset): depth below the rim
    ceiling_margin: float = 0.03
    geometry: object = None                           # BoxGeometry it was made from
    # BoxTracker verdict: known = held to a known bin (only such a box should be reported), with the
    # bin type and its probability (None, 0: none).
    known: bool = False
    type: str = None
    confidence: float = 0.

    @property
    def active(self):
        """True when at least two wall constraints exist (otherwise nothing is restricted)."""
        return len(self.constraints) >= 2

    def contains(self, points, margin=0.):
        """Boolean mask of points (..., 3, optical frame) inside the walls by margin and within floor/ceiling."""
        points = np.asarray(points, dtype=float)
        keep = np.isfinite(points).all(axis=-1)
        if self.active:
            for normal, offset in self.constraints:
                keep &= points @ normal + offset >= margin
            for (normal, offset), margin in self.limits():
                keep &= points @ normal + offset >= -margin
        return keep

    def limits(self):
        """Floor and ceiling half-spaces with their own margins."""
        return [(plane, margin) for plane, margin in
                ((self.floor, self.floor_margin), (self.ceiling, self.ceiling_margin)) if plane is not None]

    def mask_depth(self, depth, intrinsics, margin=0.):
        """Copy of the depth image with pixels outside the bin volume set to NaN (unchanged if inactive)."""
        if not self.active:
            return depth
        depth = np.asarray(depth)
        height, width = depth.shape
        x = ((np.arange(width) - intrinsics.cx) / intrinsics.fx)[None, :]
        y = ((np.arange(height) - intrinsics.cy) / intrinsics.fy)[:, None]
        # n.p + d with p = depth * ray, without building the point image.
        keep = np.isfinite(depth)
        with np.errstate(invalid='ignore'):
            for normal, offset in self.constraints:
                keep &= depth * (normal[0] * x + normal[1] * y + normal[2]) + offset >= margin
            for (normal, offset), limit in self.limits():
                keep &= depth * (normal[0] * x + normal[1] * y + normal[2]) + offset >= -limit
        return np.where(keep, depth, np.nan)

    def overlay(self, intrinsics):
        """Contour segments projected to pixels, as a dict for drawing (active, status, segments)."""
        segments = []
        for points, state, level in self.segments:
            uv = intrinsics.project(points)
            if np.isfinite(uv).all() and np.all(points[:, 2] > 0):
                segments.append(dict(points=uv.tolist(), observed=state == MEASURED, held=state == HELD,
                                     level=level))
        return dict(active=self.active, status=self.status, segments=segments)


@dataclass
class BoxGeometry:
    """Measured bin in a camera optical frame: floor plane, in-floor axes, contours and wall states."""
    normal: np.ndarray   # floor normal, toward the camera
    offset: float        # normal.p + offset = height above the floor
    axes: np.ndarray     # 2 x 3 in-floor directions a, b; (a, b, normal) right-handed
    bounds: np.ndarray   # 2 x 2 bottom contour [lo, hi] along each axis: a wall, or the floor seen
    walls: np.ndarray    # 2 x 2: MEASURED in this frame, HELD from earlier frames, or 0 (no wall)
    rim: float           # wall height above the floor
    seen: np.ndarray     # 2 x 2 stamp at which each wall was last measured
    top: np.ndarray = None   # 2 x 2 top contour (inner rim edges) at the rim height
    rim_seen: bool = False   # rim height measured, not assumed

    def __post_init__(self):
        if self.top is None:
            self.top = self.bounds.copy()

    def moved(self, motion):
        """The box in a new camera frame; motion maps the old camera frame into the new one."""
        rotation, translation = motion[:3, :3], motion[:3, 3]
        normal = rotation @ self.normal
        axes = self.axes @ rotation.T
        shift = (axes @ translation)[:, None]
        return replace(self, normal=normal, offset=self.offset - normal @ translation, axes=axes,
                       bounds=self.bounds + shift, top=self.top + shift)

    def inside(self, points, margin=0.):
        """Mask of points (..., 3) inside every wall of the box by margin (sides without a wall do not restrict)."""
        keep = np.ones(points.shape[:-1], bool)
        for k in range(2):
            along = points @ self.axes[k]
            if self.walls[k, 0]:
                keep &= along >= self.bounds[k, 0] + margin
            if self.walls[k, 1]:
                keep &= along <= self.bounds[k, 1] - margin
        return keep

    def boundary(self, config):
        """BoxBoundary (constraints, floor, ceiling and drawing segments) of this geometry."""
        result = BoxBoundary(floor=(self.normal, self.offset), floor_margin=config['box_floor_margin'],
                             geometry=self)
        if self.rim_seen:
            result.ceiling = (-self.normal, self.rim - self.offset)
            result.ceiling_margin = config['box_top_margin']
        for k in range(2):
            for j in range(2):
                if not self.walls[k, j]:
                    continue
                # Inside: the inner side of the plane through the bottom and the top edge of the wall.
                out = 1. if j else -1.
                slope = float(np.clip((self.top[k, j] - self.bounds[k, j]) * out / max(self.rim, .01),
                                      0., MAX_DRAFT))
                normal = -out * self.axes[k] + slope * self.normal
                offset = out * self.bounds[k, j] + slope * self.offset
                scale = math.sqrt(1. + slope * slope)
                result.constraints.append((normal / scale, offset / scale))
        a, b = self.axes
        for level, contour, height in (('bottom', self.bounds, 0.), ('top', self.top, self.rim)):
            lift = (height - self.offset) * self.normal
            (a0, a1), (b0, b1) = contour
            corner = lambda s, t: s * a + t * b + lift
            ends = {(0, 0): (corner(a0, b0), corner(a0, b1)), (0, 1): (corner(a1, b0), corner(a1, b1)),
                    (1, 0): (corner(a0, b0), corner(a1, b0)), (1, 1): (corner(a0, b1), corner(a1, b1))}
            for (k, j), points in ends.items():
                result.segments.append((np.array(points), int(self.walls[k, j]), level))
        walls, held = int((self.walls > 0).sum()), int((self.walls == HELD).sum())
        size = ' x '.join(f'{100 * (hi - lo):.0f}' if all(self.walls[k]) else '?'
                          for k, (lo, hi) in enumerate(self.bounds))
        depth = f'{100 * self.rim:.0f} cm deep' if self.rim_seen else 'rim not seen'
        text = f'{walls}/4 box walls' + (f' ({held} held)' if held else '') + f', {size} cm, {depth}'
        if not result.active:
            text += '; too few walls, search unrestricted'
        elif walls < 4:
            text += '; missing sides unrestricted'
        result.status = text
        return result


# Character of each wall state in the side string of world_box.
SIDE_STATES = {0: '-', MEASURED: 'M', HELD: 'H'}


def world_box(geometry, camera):
    """The bin in the parent frame of camera (a 4 x 4 parent_T_camera_optical pose).

    Returns (parent_T_box, bottom, top, rim, sides): parent_T_box has its origin on the floor at
    the centre of the bottom contour, x and y along the bin sides and z up; bottom and top are
    the contours [[x0, y0], [x1, y1]] in that frame (metres); rim is the wall height (metres);
    sides gives each side's state ('M' measured, 'H' held, '-' only the floor seen) in the
    order x-, x+, y-, y+.
    """
    centre = geometry.bounds.mean(axis=1)
    box = np.eye(4)
    box[:3, :3] = np.column_stack([geometry.axes[0], geometry.axes[1], geometry.normal])
    box[:3, 3] = centre @ geometry.axes - geometry.offset * geometry.normal
    states = ''.join(SIDE_STATES[int(state)] for state in geometry.walls.ravel())
    return (camera @ box, (geometry.bounds - centre[:, None]).T, (geometry.top - centre[:, None]).T,
            float(geometry.rim), states)


def detect_box(depth, intrinsics, config):
    """Bin of one frame with the floor-first search, without history; returns a BoxBoundary.

    depth: H x W metres in the optical frame; config: BOX_DEFAULTS keys plus min_z, max_z, roi.
    """
    config = {**BOX_DEFAULTS, **config}
    if not config['box_boundary']:
        return BoxBoundary(status='box boundary disabled')
    if depth is None or intrinsics is None:
        return BoxBoundary(status='no depth')
    geometry, reason = measure_box(depth, intrinsics, config)
    return geometry.boundary(config) if geometry is not None else BoxBoundary(status=reason)


def fuse(prior, measured, stamp, config):
    """Measured box smoothed with the prior one and completed by its held walls.

    Returns a BoxGeometry, or None when the two are not the same box (the measurement then
    replaces the prior).
    """
    agree = float(np.clip(prior.normal @ measured.normal, -1., 1.))
    if agree < math.cos(math.radians(8.)) or abs(prior.offset - measured.offset) > .03:
        return None
    prior = aligned(prior, measured.axes)
    if prior is None:
        return None
    w = config['box_smoothing']
    if agree > math.cos(math.radians(2.)) and abs(prior.offset - measured.offset) < .01:
        normal = prior.normal + w * (measured.normal - prior.normal)
        normal /= np.linalg.norm(normal)
        offset = prior.offset + w * (measured.offset - prior.offset)
        a = prior.axes[0] + w * (measured.axes[0] - prior.axes[0])
    else:
        normal, offset, a = measured.normal, measured.offset, measured.axes[0]
    a = a - normal * (normal @ a)
    a /= np.linalg.norm(a)
    axes = np.stack([a, np.cross(normal, a)])
    bounds, walls, seen = measured.bounds.copy(), measured.walls.copy(), measured.seen.copy()
    top = measured.top.copy()
    for k in range(2):
        both = [j for j in range(2) if prior.walls[k, j] and measured.walls[k, j]]
        # A rigid bin moves as a whole: a held wall follows the walls still measured.
        shift = np.mean([measured.bounds[k, j] - prior.bounds[k, j] for j in both]) if both else 0.
        for j in range(2):
            change = measured.bounds[k, j] - prior.bounds[k, j]
            if measured.walls[k, j]:
                if prior.walls[k, j] and abs(change) < .01:
                    bounds[k, j] = prior.bounds[k, j] + w * change
                    top[k, j] = prior.top[k, j] + w * (measured.top[k, j] - prior.top[k, j])
            elif prior.walls[k, j]:
                held = prior.bounds[k, j] + shift
                # Floor seen clearly beyond the held wall means the wall is no longer there.
                beyond = (measured.bounds[k, j] - held) * (1 if j else -1)
                if beyond < .015:
                    bounds[k, j], walls[k, j], seen[k, j] = held, HELD, prior.seen[k, j]
                    top[k, j] = prior.top[k, j] + shift
    if measured.rim_seen and prior.rim_seen:
        rim = prior.rim + w * (measured.rim - prior.rim)
    else:
        rim = measured.rim if measured.rim_seen else prior.rim
    return BoxGeometry(normal, offset, axes, bounds, walls, rim, seen, top,
                       measured.rim_seen or prior.rim_seen)


def aligned(prior, axes, max_angle=8.):
    """The prior box expressed on the measured axes (a rectangle can be framed four ways); None if too different."""
    dots = prior.axes @ axes.T
    first = int(np.argmax(np.abs(dots[:, 0])))
    if abs(dots[first, 0]) < math.cos(math.radians(max_angle)):
        return None
    bounds, top, walls, seen, new_axes = [], [], [], [], []
    for k, source in enumerate((first, 1 - first)):
        sign = 1. if dots[source, k] > 0 else -1.
        flip = slice(None, None, 1 if sign > 0 else -1)
        bounds.append(sign * prior.bounds[source][flip])
        top.append(sign * prior.top[source][flip])
        walls.append(prior.walls[source][flip])
        seen.append(prior.seen[source][flip])
        new_axes.append(sign * prior.axes[source])
    return replace(prior, axes=np.array(new_axes), bounds=np.array(bounds, float), top=np.array(top, float),
                   walls=np.array(walls), seen=np.array(seen))


def measure_box(depth, intrinsics, config, prior=None, stamp=0.):
    """Floor-first measurement of one frame.

    Returns (BoxGeometry with walls MEASURED or 0, '') or (None, reason). prior (a BoxGeometry in
    this camera frame) focuses the floor search; stamp is stored per measured wall.
    """
    c = {**BOX_DEFAULTS, **config}
    stride = max(1, int(c['box_stride']))
    threshold = c['box_floor_threshold']
    depth = np.asarray(depth, dtype=np.float32)
    rows = np.arange(0, depth.shape[0], stride)
    cols = np.arange(0, depth.shape[1], stride)
    z = depth[::stride, ::stride]
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(z) & (z >= c['min_z']) & (z <= c['max_z'])
    window = np.ones(z.shape, bool)
    roi = pixel_roi(c.get('roi'), depth.shape[1], depth.shape[0])
    if roi is not None:
        r0, r1, c0, c1 = roi
        window = ((rows >= r0) & (rows < r1))[:, None] & ((cols >= c0) & (cols < c1))[None, :]
        valid &= window
    if valid.sum() < 300:
        return None, 'too few depth readings'
    z = np.where(valid, z, 0.)
    xyz = np.stack([((cols - intrinsics.cx) / intrinsics.fx)[None, :] * z,
                    ((rows - intrinsics.cy) / intrinsics.fy)[:, None] * z, z], axis=-1)

    # Floor candidates: planes facing the camera, sampled mostly under the previous bin
    # (else under the image centre) and partly over the whole image, best supported first.
    focus = None
    if prior is not None:
        focus = valid & prior.inside(xyz, -.01) & (np.abs(xyz @ prior.normal + prior.offset) < .03)
        if focus.sum() < 300:
            focus = None
    if focus is None:
        inside_rows, inside_cols = np.nonzero(window.any(axis=1))[0], np.nonzero(window.any(axis=0))[0]
        r0, r1 = inside_rows[0], inside_rows[-1] + 1
        c0, c1 = inside_cols[0], inside_cols[-1] + 1
        focus = np.zeros_like(valid)
        focus[r0 + (r1 - r0) // 4:r1 - (r1 - r0) // 4, c0 + (c1 - c0) // 4:c1 - (c1 - c0) // 4] = True
        focus &= valid
    if focus.sum() < 200:
        return None, 'too few depth readings near the centre'
    random = np.random.default_rng(0)
    central, everywhere = xyz[focus], xyz[valid]
    samples = np.concatenate([central[random.choice(len(central), min(len(central), 1400), replace=False)],
                              everywhere[random.choice(len(everywhere), min(len(everywhere), 600),
                                                       replace=False)]]).astype(float)
    planes = lowest_first(list(floor_planes(samples, threshold, random, math.radians(c['box_floor_max_tilt']),
                          None if prior is None else (prior.normal, prior.offset))), threshold)
    pixel_area = z * z * stride * stride / (intrinsics.fx * intrinsics.fy)
    reach = max(1, int(round(c['box_wall_search_px'] / stride)))
    reason = 'no floor plane facing the camera'
    # The first candidate that is a bin floor: a region with walls rising at its edge.
    # A wall face taken for the floor fails here, as it ends in a drop at its top.
    for normal, offset, _ in planes:
        height = xyz @ normal + offset
        on_floor = valid & (np.abs(height) < threshold)
        # Floor pieces joined across the tops of large parts; their edges are not floor edges.
        labels, count = ndimage.label(on_floor | plateaus(height, valid, np.sqrt(pixel_area), threshold))
        found = bin_floor(labels, count, focus, pixel_area, (c['box_wall_min_length'] / 2) ** 2,
                          height, valid, reach, c['box_wall_min_height'])
        if found is None:
            reason = 'no bin floor: a wall face or the floor around the walls, not inside them'
            continue
        component, region = found
        component = component & on_floor
        outline = component & ~ndimage.binary_erosion(region, border_value=1)
        outline &= ndimage.binary_erosion(window, border_value=0)  # an image/ROI cut is not a wall
        # Wall evidence: the floor edge where something rises within reach of it.
        tall = valid & (height > c['box_wall_min_height'])
        edge = outline & ndimage.maximum_filter(tall, size=2 * reach + 1)
        if edge.sum() >= 20:
            break
        reason = 'floor found, but no wall rises at its edge'
    else:
        return None, reason
    e1 = np.eye(3)[int(abs(normal[0]) > .9)]
    e1 = e1 - normal * (normal @ e1)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(normal, e1)
    points = xyz[edge].astype(float)
    flat = np.stack([points @ e1, points @ e2], axis=1)
    floor_flat = xyz[component][::max(1, int(component.sum()) // 20000)].astype(float)
    floor_flat = np.stack([floor_flat @ e1, floor_flat @ e2], axis=1)
    angle = orientation(*flat.T)
    bounds, side, near = fit_sides(flat, floor_flat, angle)
    if bounds is None:
        return None, 'floor region too small for a bin'
    # The histogram angle is good to about a degree; the straight runs of floor edge along
    # each side refine it to about a tenth (a degree is ~2 mm at the corners of a 25 cm bin).
    angle = refine_angle(flat, side, near, angle)
    bounds, side, near = fit_sides(flat, floor_flat, angle)
    if bounds is None or min(np.ptp(bounds, axis=1)) < c['box_wall_min_length'] / 2:
        return None, 'floor region too small for a bin'
    a = math.cos(angle) * e1 + math.sin(angle) * e2
    axes = np.stack([a, np.cross(normal, a)])
    coords = points @ axes.T
    walls = np.zeros((2, 2), int)
    for s in range(4):
        k, j = divmod(s, 2)
        chosen = near & (side == s)
        cover = len(np.unique(np.floor(coords[chosen, 1 - k] / .005))) * .005
        if chosen.sum() >= 8 and cover >= c['box_wall_min_length']:
            walls[k, j] = MEASURED
    if not walls.any():
        return None, 'no wall along the floor edge'

    # Per wall, outward from the floor edge: its face (seen when the wall is on the far side)
    # and its rim. Bottom contour: the face followed down to the floor; when the wall hides the
    # floor next to it (no face seen), the first rising points, i.e. the inner rim edge.
    # Top contour: the inner edge of the highest part of the wall.
    rising = valid & (height > 2 * threshold) & ~region
    risen = xyz[rising].astype(float)
    risen_coords, risen_height = risen @ axes.T, risen @ normal + offset
    top = bounds.copy()
    rims, leans, hidden = [], [], []
    for k, j in zip(*np.nonzero(walls)):
        out = 1. if j else -1.
        edge_at = bounds[k, j]
        beyond = (risen_coords[:, k] - edge_at) * out
        along = risen_coords[:, 1 - k]
        lane = (beyond > -.003) & (along > bounds[1 - k, 0] + .02) & (along < bounds[1 - k, 1] - .02)
        chosen = lane & (beyond < WALL_REACH)
        if chosen.sum() < 8:
            continue
        first = max(0., float(np.quantile(beyond[chosen], .1)))
        # This wall only (its face, then its rim): one unbroken run outward. Anything standing
        # beyond it (a neighbouring box) is past a gap where nothing rises.
        run = lane & (beyond < first + RIDGE)
        steps = np.floor(np.maximum(beyond[run] - first, 0.) / .003).astype(int)
        counts = np.bincount(steps, minlength=int(round(RIDGE / .003)) + 3)
        end = .003 * int(np.nonzero((counts[:-1] == 0) & (counts[1:] == 0))[0][0])
        if end >= RIDGE - .006:
            # Still raised RIDGE out. The top of a part is flat or gently tilted there, whereas a tall
            # wall face seen from above is steep (heights spread over little outward distance).
            far = run & (beyond > first + .03)
            steep = far.sum() >= 8 and (np.ptp(np.quantile(risen_height[far], [.1, .9])) >
                                        np.ptp(np.quantile(beyond[far], [.1, .9])) + .01)
            if not steep:
                walls[k, j] = 0  # the top of a part, not a wall
                continue
        wall = run & (beyond < first + end)
        rim = float(np.quantile(risen_height[wall], .9))
        start, face_seen = first, False
        face = wall & (risen_height < rim - .01)
        # The inner face is only visible from the inner side of the wall (the camera is at the
        # origin); from outside, the face seen is the outer one and the inner one is hidden.
        inner_view = -edge_at * out < first
        if inner_view and face.sum() >= 20 and np.ptp(risen_height[face]) >= .02:
            levels = np.floor(risen_height[face] / .01)
            line = [(np.median(risen_height[face][levels == level]),
                     np.quantile(beyond[face][levels == level], .1))
                    for level in np.unique(levels) if (levels == level).sum() >= 3]
            if len(line) >= 2:
                _, at_floor = np.polyfit(*np.array(line).T, 1)
                start, face_seen = float(np.clip(at_floor, 0., first)), True
        bounds[k, j] = edge_at + out * start
        top[k, j] = bounds[k, j]
        upper = wall & (risen_height > rim - .01)
        if upper.sum() >= 5 and rim >= c['box_wall_min_height']:
            rims.append(rim)
            rise = max(start, float(np.quantile(beyond[upper], .1)))
            top[k, j] = edge_at + out * rise
            if face_seen:
                leans.append((rise - start) / rim)
            else:
                hidden.append((k, j, edge_at, rise))
    # A wall hiding the floor next to it shows only its rim; the walls of one bin lean alike, so
    # its bottom edge is its rim edge brought down by the lean of the walls whose face is seen.
    if leans:
        lean = float(np.median(leans))
        for k, j, edge_at, rise in hidden:
            out = 1. if j else -1.
            bounds[k, j] = edge_at + out * max(0., rise - lean * float(np.median(rims)))
    if not walls.any():
        return None, 'no wall along the floor edge (only tops of parts)'
    for k in range(2):
        if walls[k].all() and bounds[k, 1] - bounds[k, 0] < c['box_wall_min_length']:
            return None, 'walls too close for a bin'
    rim = float(np.median(rims)) if rims else c['box_wall_min_height']
    seen = np.where(walls > 0, stamp, -np.inf)
    return BoxGeometry(normal, float(offset), axes, bounds, walls, rim, seen, top, bool(rims)), ''


def rotate(flat, angle):
    """In-floor coordinates (2 columns) expressed on the axes rotated by angle (rad)."""
    cos, sin = math.cos(angle), math.sin(angle)
    return flat @ np.array([[cos, -sin], [sin, cos]])


def fit_sides(flat, floor_flat, angle, tolerance=.015):
    """Bottom contour [lo, hi] per axis, each edge point's side and whether it is near that side.

    Sides are numbered 0..3 (a lo, a hi, b lo, b hi); the floor ends where the wall begins.
    tolerance is in metres.
    """
    coords = rotate(flat, angle)
    bounds = np.quantile(rotate(floor_flat, angle), [.01, .99], axis=0).T
    for _ in range(3):
        distance = np.abs(coords[:, [0, 0, 1, 1]] - bounds.ravel())
        side = np.argmin(distance, axis=1)
        near = distance[np.arange(len(side)), side] < tolerance
        for s in range(4):
            k, j = divmod(s, 2)
            chosen = near & (side == s)
            if chosen.sum() >= 8:
                # Parts against a wall only pull the floor edge inward: bias the edge outward.
                bounds[k, j] = np.quantile(coords[chosen, k], .7 if j else .3)
    return bounds, side, near


def refine_angle(flat, side, near, angle):
    """Rectangle angle refined from straight-line fits to the edge points of each side.

    Only the middle of each side (away from corners) is used, outliers (parts at the wall) are
    dropped, and sides are weighted by their length.
    """
    coords = rotate(flat, angle)
    sums = np.zeros(2)
    for s in range(4):
        k = s // 2
        chosen = near & (side == s)
        if chosen.sum() < 20:
            continue
        along = coords[chosen, 1 - k]
        lo, hi = np.quantile(along, [.1, .9])
        middle = (along >= lo) & (along <= hi)
        if middle.sum() < 15 or hi - lo < .04:
            continue
        x, y = along[middle], coords[chosen, k][middle]
        keep = np.ones(len(x), bool)
        for _ in range(2):
            slope, intercept = np.polyfit(x[keep], y[keep], 1)
            residual = np.abs(y - slope * x - intercept)
            keep = residual <= max(.002, 2.5 * np.median(residual[keep]))
        # A side along b rotated by atan(slope) turns the a axis the opposite way.
        turn = (1. if k == 1 else -1.) * math.atan(slope)
        sums += (hi - lo) * np.array([math.cos(4 * turn), math.sin(4 * turn)])
    if not sums.any():
        return angle
    return angle + math.atan2(sums[1], sums[0]) / 4


def plateaus(height, valid, pixel, threshold):
    """Mask of raised surfaces wider than PLATEAU_WIDTH and flatter than PLATEAU_SLOPE: tops of large parts.

    pixel: size of each (decimated) pixel on the scene, in metres.
    """
    weights = ndimage.uniform_filter(valid.astype(np.float32), 5)
    smooth = ndimage.uniform_filter(np.where(valid, height, 0.).astype(np.float32), 5) / np.maximum(weights, 1e-6)
    slope = np.zeros(height.shape, np.float32)
    slope[:, 2:-2] = np.abs(smooth[:, 4:] - smooth[:, :-4])
    slope[2:-2] = np.maximum(slope[2:-2], np.abs(smooth[4:] - smooth[:-4]))
    flat = (valid & (weights > .6) & (height > threshold) & (height < .25) &
            (slope < PLATEAU_SLOPE * 4 * np.maximum(pixel, 1e-6)))
    if not flat.any():
        return flat
    size = 2 * max(2, int(round(PLATEAU_WIDTH / 2 / float(np.median(pixel[valid]))))) + 1
    # Wide: flat across a whole PLATEAU_WIDTH square, apart from missing readings (speckle).
    seen = ndimage.uniform_filter(valid.astype(np.float32), size)
    core = (seen > .5) & (ndimage.uniform_filter(flat.astype(np.float32), size) > .95 * seen)
    wide = ndimage.maximum_filter(core, size) & flat
    # Extend across the step at the part's edge down to the floor around it, never up onto
    # anything higher than the part (a wall rim next to it): no way out of the bin across a wall.
    top = ndimage.maximum_filter(np.where(wide, height, -np.inf).astype(np.float32), 13)
    return ndimage.maximum_filter(wide, 13) & valid & (height > -threshold) & (height <= top + .01)


def bin_floor(labels, count, focus, pixel_area, min_area, height, valid, reach, min_rise,
              min_solidity=.7):
    """(component, component with enclosed holes) of the bin floor, or None.

    The floor plane also holds the table around the bin (a bin floor is a few mm thick). That
    outer floor is told apart by shape: around a whole bin it encloses another large floor
    region (the bin's), and around a bin cut by the image it is not convex. A bin floor is
    convex in the image, even where the image edge cuts it.

    A wall face can be convex and well supported too, but it is not the bottom of anything:
    past its top edge the view drops behind its plane, while everything at the edge of the
    real floor rises from it (walls, parts) or is not seen.
    """
    area = np.bincount(labels.ravel(), weights=pixel_area.ravel(), minlength=count + 1)
    # Regions under the focus first; a large region elsewhere is still tried.
    score = (np.bincount(labels[focus], minlength=count + 1) +
             .01 * np.bincount(labels.ravel(), minlength=count + 1))
    score[(area < min_area) | (np.arange(count + 1) == 0)] = 0
    tried = set()
    while True:
        best = int(np.argmax(score))
        if score[best] <= 0 or best in tried:
            return None
        tried.add(best)
        score[best] = 0
        component = labels == best
        outside, _ = ndimage.label(~component)
        border = np.unique(np.concatenate([outside[0], outside[-1], outside[:, 0], outside[:, -1]]))
        region = component | ((outside > 0) & ~np.isin(outside, border))
        inner = [n for n in np.unique(labels[region & ~component]) if n and area[n] >= min_area]
        if inner:
            score[inner] = np.inf  # look inside next
            continue
        rows, cols = np.nonzero(component & ~ndimage.binary_erosion(component))
        try:
            hull = ConvexHull(np.stack([rows, cols], axis=1)).volume
        except (QhullError, ValueError):
            continue
        if region.sum() < min_solidity * hull:
            continue
        ring = ndimage.maximum_filter(region, size=2 * reach + 1) & ~region & valid
        drop = int((ring & (height < -DROP)).sum())
        rise = int((ring & (height > min_rise)).sum())
        if drop > max(10, .2 * (drop + rise)):
            continue
        return component, region


def lowest_first(planes, threshold, parallel=math.radians(30.)):
    """Order floor candidates with the floor first: of nearly parallel planes, the one the others lie above.

    A large part can outvote the floor near the centre of the view, but it lies on the floor,
    never under it. Otherwise the order (support, prior) is kept.
    """
    def above(j, i):
        (ni, di, _), (nj, _, points) = planes[i], planes[j]
        return ni @ nj > math.cos(parallel) and np.median(points @ ni + di) > 2 * threshold
    under = [sum(above(j, i) for j in range(len(planes)) if j != i) for i in range(len(planes))]
    return [planes[i] for i in sorted(range(len(planes)), key=lambda i: -under[i])]


def floor_planes(points, threshold, random, max_tilt, prior=None, iterations=96, count=3):
    """Yield up to count distinct planes (normal, offset, inlier points) with the camera above them.

    Planes come most supported first. A plane tilted more than max_tilt (rad) from the view
    direction is a wall seen from inside the bin, never the floor. The prior plane comes first
    unless another one is clearly better supported.
    """
    view = -np.median(points, axis=0)
    view /= np.linalg.norm(view)
    remaining = points
    for search in range(count):
        if len(remaining) < max(50, .1 * len(points)):
            break
        picks = random.integers(0, len(remaining), size=(iterations, 3))
        a, b, c = remaining[picks[:, 0]], remaining[picks[:, 1]], remaining[picks[:, 2]]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        good = lengths > 1e-9
        normals = normals[good] / lengths[good, None]
        offsets = -np.einsum('nd,nd->n', normals, a[good])
        use_prior = prior is not None and search == 0
        if use_prior:
            normals = np.vstack([normals, prior[0]])
            offsets = np.append(offsets, prior[1])
        flip = offsets < 0
        normals[flip], offsets[flip] = -normals[flip], -offsets[flip]
        counts = (np.abs(remaining @ normals.T + offsets) < threshold).sum(axis=0)
        counts[normals @ view < math.cos(max_tilt)] = 0
        best = int(np.argmax(counts))
        if use_prior and counts[-1] >= .85 * counts[best]:
            best = len(counts) - 1
        if counts[best] < max(50, .1 * len(points)):
            break
        normal, offset = normals[best], offsets[best]
        for _ in range(2):
            inliers = np.abs(remaining @ normal + offset) < threshold
            normal, offset = fit_plane(remaining[inliers], normal)
        if offset > 0 and normal @ view >= math.cos(max_tilt):
            yield normal, float(offset), remaining[np.abs(remaining @ normal + offset) < threshold]
        remaining = remaining[np.abs(remaining @ normal + offset) >= threshold]


def orientation(u, v, step=.003):
    """Angle in [-45, 45) degrees (returned in rad) of the rectangle whose sides the in-floor points lie on.

    It is the rotation that concentrates both projections of (u, v) the most.
    """
    def scores(angles):
        cos, sin = np.cos(angles), np.sin(angles)
        total = 0.
        for projection in (u[:, None] * cos + v[:, None] * sin, v[:, None] * cos - u[:, None] * sin):
            bins = np.floor(projection / step).astype(np.int64)
            bins -= bins.min(axis=0)
            size = int(bins.max()) + 2
            counts = np.bincount((bins + np.arange(len(angles)) * size).ravel(),
                                 minlength=len(angles) * size).reshape(len(angles), size)
            # Count neighbouring bins together, so a line on a bin border scores as one line.
            total = total + ((counts[:, 1:] + counts[:, :-1]).astype(float) ** 2).sum(axis=1)
        return total
    coarse = np.deg2rad(np.arange(-45., 45., 1.))
    best = coarse[int(np.argmax(scores(coarse)))]
    fine = best + np.deg2rad(np.arange(-1., 1.01, .1))
    best = fine[int(np.argmax(scores(fine)))]
    return (best + math.pi / 4) % (math.pi / 2) - math.pi / 4


# Known bin types, sizes in metres as (short side, long side): rim, the opening at the top
# (where the inner wall faces meet the rim); floor, the inner floor (the walls lean out 4
# degrees); depth, from the floor to the rim; outer, the outer edge of the rim. Small and
# medium are measured on the bin meshes; for the large one the outer size was measured and
# rim and floor are derived from the medium's construction.
BIN_MODELS = (
    dict(name='small', rim=(.1763, .2633), floor=(.1567, .2437), depth=.145, outer=(.199, .301)),
    dict(name='medium', rim=(.2773, .3623), floor=(.2507, .3357), depth=.195, outer=(.300, .400)),
    dict(name='large', rim=(.3476, .5065), floor=(.3210, .4799), depth=.195, outer=(.3703, .5442)),
)
# Seen from above, the view drops at least this much (metres) from the top of the walls to
# what lies around the bin.
RIM_DROP = .05
# Settings of the known-bin model used by BoxTracker.
MODEL_DEFAULTS = dict(
    box_model_sigma=.015,           # m: spread of a measured side about the bin model's
    box_model_gate=3.,              # a side more than this many sigmas off cannot be that bin
    box_model_memory=.9,            # evidence kept per frame (older frames weigh less)
    # Box confidence gate: probability of the best bin needed to hold the box to it ...
    min_box_confidence=.9,
    box_model_lock_frames=6,        # ... after this many frames with evidence
    box_model_move=.04,             # m: a held bin counts as seen again within this shift ...
    box_model_turn=8.,              # ... and this turn (degrees)
    box_model_relocate_frames=6,    # a bin seen elsewhere this many frames in a row was moved
    box_model_smoothing=.3,         # smoothing of a held bin's walls
    # Optional rules, on by default (False / 180 disables them):
    box_model_repair=True,          # drop a wall outside the image that makes the box too wide for every bin
    box_model_single_side=True,     # a fully measured side that only one known bin fits is evidence too
    box_model_single_side_weight=.75,  # ... and one that several bins fit counts at this weight (0 = none)
    box_max_tilt=20.,               # deg: a box whose floor normal is further from the parent-frame vertical is dropped
)

# Steep: a wall normal within this of the floor plane (cos of its angle to the up direction).
STEEP = .6
# Inlier distance (metres) of wall plane fits.
WALL_THRESHOLD = .006


def grid(depth, intrinsics, c):
    """Decimated (by box_stride) organised point grid of the depth image and its validity mask."""
    stride = max(1, int(c['box_stride']))
    rows = np.arange(0, depth.shape[0], stride)
    cols = np.arange(0, depth.shape[1], stride)
    z = np.asarray(depth, np.float32)[::stride, ::stride]
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(z) & (z >= c['min_z']) & (z <= c['max_z'])
    roi = pixel_roi(c.get('roi'), depth.shape[1], depth.shape[0])
    if roi is not None:
        r0, r1, c0, c1 = roi
        valid &= ((rows >= r0) & (rows < r1))[:, None] & ((cols >= c0) & (cols < c1))[None, :]
    z = np.where(valid, z, 0.)
    xyz = np.stack([((cols - intrinsics.cx) / intrinsics.fx)[None, :] * z,
                    ((rows - intrinsics.cy) / intrinsics.fy)[:, None] * z, z], axis=-1)
    return xyz, valid


def grid_normals(xyz, valid, step=2, max_jump=.01):
    """Normals toward the camera from grid neighbours `step` cells away, where depth is continuous."""
    normals = np.zeros_like(xyz)
    ok = np.zeros(valid.shape, bool)
    s = step
    du = xyz[s:-s, 2 * s:] - xyz[s:-s, :-2 * s]
    dv = xyz[2 * s:, s:-s] - xyz[:-2 * s, s:-s]
    n = np.cross(du, dv)
    length = np.linalg.norm(n, axis=-1)
    good = (valid[s:-s, 2 * s:] & valid[s:-s, :-2 * s] & valid[2 * s:, s:-s] & valid[:-2 * s, s:-s] &
            valid[s:-s, s:-s] & (length > 1e-12) & (np.abs(du[..., 2]) < max_jump) & (np.abs(dv[..., 2]) < max_jump))
    n = np.where(good[..., None], n / np.maximum(length, 1e-12)[..., None], 0.)
    flip = np.einsum('ijk,ijk->ij', n, xyz[s:-s, s:-s]) > 0
    n[flip] *= -1
    normals[s:-s, s:-s], ok[s:-s, s:-s] = n, good
    return normals, ok


def steep_planes(points, random, count=8, iterations=150):
    """Yield planes (normal toward the camera, offset > 0, inlier mask) through the steep points."""
    remaining = np.arange(len(points))
    for _ in range(count):
        if len(remaining) < 150:
            return
        candidates = points[remaining]
        picks = random.integers(0, len(candidates), size=(iterations, 3))
        a, b, c = candidates[picks[:, 0]], candidates[picks[:, 1]], candidates[picks[:, 2]]
        normals = np.cross(b - a, c - a)
        lengths = np.linalg.norm(normals, axis=1)
        good = lengths > 1e-9
        normals, a = normals[good] / lengths[good, None], a[good]
        offsets = -np.einsum('nd,nd->n', normals, a)
        counts = (np.abs(candidates @ normals.T + offsets) < WALL_THRESHOLD).sum(axis=0)
        best = int(np.argmax(counts))
        if counts[best] < 150:
            return
        normal, offset = normals[best], offsets[best]
        for _ in range(2):
            inliers = np.abs(candidates @ normal + offset) < WALL_THRESHOLD
            normal, offset = fit_plane(candidates[inliers], -candidates[inliers].mean(axis=0))
        inliers = np.abs(candidates @ normal + offset) < WALL_THRESHOLD
        mask = np.zeros(len(points), bool)
        mask[remaining[inliers]] = True
        if offset < 0:
            normal, offset = -normal, -offset
        yield normal, float(offset), mask
        remaining = remaining[~inliers]


def up_from_walls(walls, up):
    """Unit direction perpendicular to the horizontal lines of the walls (refined from `up`)."""
    for _ in range(4):
        lines = []
        for normal, _, _ in walls:
            line = np.cross(normal, up)
            if np.linalg.norm(line) > 1e-6:
                lines.append(line / np.linalg.norm(line))
        if not lines:
            return up
        lines = np.array(lines)
        if np.linalg.matrix_rank(lines, tol=.2) >= 2:
            new = np.linalg.eigh(lines.T @ lines)[1][:, 0]
        else:
            new = up - lines[0] * (up @ lines[0])
        new /= np.linalg.norm(new)
        up = new if new @ up > 0 else -new
    return up


def wall_candidates(depth, intrinsics, config, up=None):
    """Steep wall planes of one frame.

    Returns (candidates, up direction, xyz grid, valid grid), or (None, reason, None, None).
    Each candidate is (normal, offset, inlier points, cut by the image border); steep planes are
    at least box_wall_min_length long and 2 x box_wall_min_height high (metres). up is the
    estimated floor normal in the optical frame (default from the optical axis, -z).
    """
    c = {**BOX_DEFAULTS, **config}
    xyz, valid = grid(depth, intrinsics, c)
    if valid.sum() < 300:
        return None, 'too few depth readings', None, None
    normals, ok = grid_normals(xyz, valid)
    up = np.array([0., 0., -1.]) if up is None else up.copy()
    random = np.random.default_rng(1)
    reason = 'no steep walls around the parts'
    for _ in range(2):                       # the second pass uses the up direction found in the first
        steep = ok & (np.abs(normals @ up) < STEEP)
        if steep.sum() < 300:
            return None, reason, None, None
        points = xyz[steep].astype(float)
        rows, cols = np.nonzero(steep)
        if len(points) > 6000:
            pick = random.choice(len(points), 6000, replace=False)
            points, rows, cols = points[pick], rows[pick], cols[pick]
        h, w = valid.shape
        border = (rows < 4) | (rows >= h - 4) | (cols < 4) | (cols >= w - 4)
        candidates = []
        for normal, offset, mask in steep_planes(points, random):
            if abs(normal @ up) > STEEP:
                continue
            inliers = points[mask]
            line = np.cross(normal, up)
            line /= np.linalg.norm(line)
            along = inliers @ line
            height = inliers @ up
            if (np.ptp(np.quantile(along, [.05, .95])) < c['box_wall_min_length'] or
                    np.ptp(np.quantile(height, [.05, .95])) < 2 * c['box_wall_min_height']):
                continue
            candidates.append((normal, offset, inliers, bool(border[mask].sum() >= 5)))
        if not candidates:
            return None, reason, None, None
        up = up_from_walls([t[:3] for t in candidates], up)
    return candidates, up, xyz, valid


def measure_walls(depth, intrinsics, config, prior=None, stamp=0.):
    """Wall-first measurement of one frame: (BoxGeometry from the bin walls alone, '') or (None, reason)."""
    c = {**BOX_DEFAULTS, **config}
    candidates, up, xyz, valid = wall_candidates(depth, intrinsics, c, None if prior is None else prior.normal)
    if candidates is None:
        return None, up
    # The camera looks into the bin: the surface at the image centre is inside every wall.
    h, w = valid.shape
    centre_patch = valid[h // 3:2 * h // 3, w // 3:2 * w // 3]
    if centre_patch.sum() < 20:
        return None, 'no depth at the image centre'
    centre = np.median(xyz[h // 3:2 * h // 3, w // 3:2 * w // 3][centre_patch], axis=0)
    candidates = [t for t in candidates if centre @ t[0] + t[1] > .02]
    if not candidates:
        return None, 'no wall with the parts on its inner side'
    rim_height = max(float(np.quantile(p @ up, .98)) for _, _, p, _ in candidates)
    tall = [(n, d, p) for n, d, p, cut in candidates if cut or np.quantile(p @ up, .98) > rim_height - .04]
    # Rectangle axes from the tallest wall's horizontal inward direction.
    first = max(tall, key=lambda t: len(t[2]))[0]
    a = first - up * (first @ up)
    a /= np.linalg.norm(a)
    axes = np.stack([a, np.cross(up, a)])
    chosen = {}
    for normal, offset, inliers in tall:
        inward = normal - up * (normal @ up)
        inward /= np.linalg.norm(inward)
        for k in range(2):
            dot = inward @ axes[k]
            if abs(dot) < math.cos(math.radians(15)):
                continue
            j = 0 if dot > 0 else 1                  # inward along +axis: the low side
            position = float(np.median(inliers @ axes[k]))
            previous = chosen.get((k, j))
            if previous is None or (position > previous[0] if j == 0 else position < previous[0]):
                chosen[(k, j)] = (position, normal, offset, inliers)
    if not chosen:
        return None, 'no wall along the bin sides'
    # Inside every chosen wall lie the parts; the hidden floor is placed under the lowest of them.
    inside = valid.copy()
    for _, normal, offset, _ in chosen.values():
        inside &= xyz @ normal + offset > .005
    # A side without a wall ends where the walls along it end (otherwise the floor estimate
    # would reach the table beyond the bin).
    reach = {}
    for k in range(2):
        if (k, 0) in chosen and (k, 1) in chosen:
            continue
        along = np.concatenate([p @ axes[k] for (kk, _), (_, _, _, p) in chosen.items() if kk == 1 - k] or [np.zeros(0)])
        if len(along) >= 20:
            lo, hi = np.quantile(along, [.01, .99])
            reach[k] = (lo - .01, hi + .01)
            coord = xyz @ axes[k]
            inside &= (coord > lo - .01) & (coord < hi + .01)
    if inside.sum() < 100:
        return None, 'nothing inside the walls'
    heights = xyz[inside] @ up
    wall_low = min(float(np.quantile(p @ up, .02)) for _, _, _, p in chosen.values())
    floor = min(float(np.quantile(heights, .005)), wall_low)
    offset = -floor
    rim = rim_height - floor
    bounds = np.zeros((2, 2))
    top = np.zeros((2, 2))
    walls = np.zeros((2, 2), int)
    flat = xyz[inside] @ axes.T
    for k in range(2):
        bounds[k] = np.quantile(flat[:, k], [.01, .99])
    top[:] = bounds
    mid = [float(np.mean(bounds[k])) for k in range(2)]
    for (k, j), (_, normal, d, _) in chosen.items():
        n_axis = normal @ axes[k]
        if abs(n_axis) < .3:
            continue
        cross = (normal @ axes[1 - k]) * mid[1 - k]
        for level, target in ((floor, bounds), (rim_height, top)):
            # normal . (x axes[k] + y axes[1-k] + level up) + d = 0
            target[k, j] = -(cross + level * (normal @ up) + d) / n_axis
        walls[k, j] = MEASURED
    # A side whose wall is not seen ends where the walls along it end: a held (estimated) wall,
    # so nothing beyond the bin (a neighbouring one) is searched. When cut by the image, that is
    # the image border, where nothing is seen anyway.
    for k, (lo, hi) in reach.items():
        for j, at in ((0, lo), (1, hi)):
            if not walls[k, j]:
                bounds[k, j] = top[k, j] = at
                walls[k, j] = HELD
    for k in range(2):
        if walls[k].all() and bounds[k, 1] - bounds[k, 0] < c['box_wall_min_length']:
            return None, 'walls too close for a bin'
    # A leaning wall's top is outside its bottom; never steeper than MAX_DRAFT.
    for k, j in zip(*np.nonzero(walls)):
        out = 1. if j else -1.
        lean = float(np.clip((top[k, j] - bounds[k, j]) * out, 0., MAX_DRAFT * rim))
        top[k, j] = bounds[k, j] + out * lean
    seen = np.where(walls > 0, stamp, -np.inf)
    return BoxGeometry(up, float(offset), axes, bounds, walls, float(rim), seen, top, True), ''


def measure_bin(depth, intrinsics, config, prior=None, stamp=0.):
    """Bin geometry of one frame combining the floor-first and wall-first searches; (BoxGeometry, '') or (None, reason).

    The floor-first result is used when it finds all four walls; otherwise the wall-first box
    wins when it has more measured walls, or when, along a side measured by both, the
    floor-first box is much shorter (edges of a large flat part taken for walls).
    """
    floor_first, reason = measure_box(depth, intrinsics, config, prior, stamp)
    if floor_first is not None and (floor_first.walls > 0).sum() == 4:
        return floor_first, reason
    wall_first, _ = measure_walls(depth, intrinsics, config, prior, stamp)
    if wall_first is None:
        return floor_first, reason if floor_first is None else ''
    if floor_first is None or (wall_first.walls == MEASURED).sum() > (floor_first.walls > 0).sum():
        return wall_first, ''
    for k in range(2):
        if not floor_first.walls[k].all():
            continue
        axis = floor_first.axes[k]
        match = int(np.argmax(np.abs(wall_first.axes @ axis)))
        # The wall-first length along that side: between its walls there, or, where one is
        # missing, as far as the walls running along that side reach.
        length = lambda g, i: g.bounds[i, 1] - g.bounds[i, 0]
        if wall_first.walls[match].all():
            if length(floor_first, k) < length(wall_first, match) - .06:
                return wall_first, ''      # the edges of a large part taken for walls
    return floor_first, ''


def detect_bin(depth, intrinsics, config):
    """Bin of one frame with the combined search (measure_bin), without history; returns a BoxBoundary.

    depth: H x W metres in the optical frame; config: BOX_DEFAULTS keys plus min_z, max_z, roi.
    """
    config = {**BOX_DEFAULTS, **config}
    if not config['box_boundary']:
        return BoxBoundary(status='box boundary disabled')
    if depth is None or intrinsics is None:
        return BoxBoundary(status='no depth')
    geometry, reason = measure_bin(depth, intrinsics, config)
    return geometry.boundary(config) if geometry is not None else BoxBoundary(status=reason)


def side_sizes(geometry, k):
    """(bottom, top) extent (metres) of a box along axis k."""
    return geometry.bounds[k, 1] - geometry.bounds[k, 0], geometry.top[k, 1] - geometry.top[k, 0]


def side_error(geometry, k, model, side, measured_only=False):
    """How far axis k of a box is from a model side (metres); returns (error, compared).

    With both walls known (measured, if measured_only), the bottom contour is compared with the
    inner floor and the top contour with the rim, taking the closer (a partly seen rim measures
    short). Otherwise only the excess of the seen extent over the rim counts.
    """
    bottom, top = side_sizes(geometry, k)
    floor, rim = model['floor'][side], model['rim'][side]
    if (geometry.walls[k] == MEASURED).all() if measured_only else geometry.walls[k].all():
        return min(abs(bottom - floor), abs(top - rim) if geometry.rim_seen else np.inf), True
    return max(0., min(bottom, top) - rim), False


def full_sides(geometry):
    """Number of box axes (0, 1 or 2) along which both walls were measured."""
    return 0 if geometry is None else int((geometry.walls == MEASURED).all(axis=1).sum())


def model_fit(geometry, model, sigma, gate):
    """(likelihood 0..1, sides compared, possible) of a measured box being a known bin.

    The better of the two framings is used. A side is compared only with both walls measured
    (a held wall gives no size). The box is impossible when a compared side is more than gate
    sigmas off, a partially seen side is longer than the bin by over two sigmas, or the walls
    rise higher than the bin depth by over two sigmas (a floor guessed under the parts lies
    above the real one, never below); the likelihood is then 0.
    """
    best = (0., 0, False)
    if geometry.rim_seen and geometry.rim > model['depth'] + 2. * sigma:
        return best
    for dims in ((0, 1), (1, 0)):
        error, sides = 0., 0
        for k in range(2):
            off, compared = side_error(geometry, k, model, dims[k], measured_only=True)
            if off > (gate if compared else 2.) * sigma:
                break
            error += (off / sigma) ** 2 if compared else 0.
            sides += compared
        else:
            likelihood = math.exp(-error / 2) if sides else 0.
            if not best[2] or likelihood > best[0]:
                best = (likelihood, sides, True)
    return best


def framing(geometry, model, reference=None):
    """Model side lying along each box axis: (side for axis 0, side for axis 1), sides indexed (short, long).

    With both sides measured, the framing that fits best; otherwise the long side is placed
    where the reference box (the bin held so far) has it.
    """
    if reference is not None and not geometry.walls.astype(bool).all():
        long_reference = reference.axes[int(np.argmax(np.ptp(reference.top, axis=1)))]
        along = int(np.argmax(np.abs(geometry.axes @ long_reference)))
        return (1, 0) if along == 0 else (0, 1)

    def cost(dims):
        return sum(side_error(geometry, k, model, dims[k])[0] ** 2 for k in range(2))
    return min(((0, 1), (1, 0)), key=cost)


def snap(geometry, model, stamp, reference=None):
    """The box held to a known bin's size.

    Each side gets the model's inner floor (bottom contour) and rim (top contour), centred where
    the walls seen put it; sides without a wall are completed (held); the rim is the bin depth
    above the floor, and the floor is moved under the rim when the measured depth is off (floor
    hidden under the parts and guessed).
    """
    dims = framing(geometry, model, reference)
    bounds, top = geometry.bounds.copy(), geometry.top.copy()
    walls, seen = geometry.walls.copy(), geometry.seen.copy()
    for k in range(2):
        floor, rim = model['floor'][dims[k]], model['rim'][dims[k]]
        known = [j for j in range(2) if geometry.walls[k, j]]
        if not known:
            continue      # never a wall along this axis: the floor seen, unrestricted
        centres = []
        for j in known:
            out = 1. if j else -1.
            centres.append(geometry.bounds[k, j] - out * floor / 2)
            if geometry.rim_seen:
                centres.append(geometry.top[k, j] - out * rim / 2)
        centre = float(np.mean(centres))
        bounds[k] = centre - floor / 2, centre + floor / 2
        top[k] = centre - rim / 2, centre + rim / 2
        for j in range(2):
            if not walls[k, j]:
                walls[k, j], seen[k, j] = HELD, stamp
    offset = geometry.offset
    if geometry.rim_seen and abs(geometry.rim - model['depth']) > .03:
        offset += model['depth'] - geometry.rim
    return replace(geometry, bounds=bounds, top=top, walls=walls, seen=seen, offset=float(offset),
                   rim=float(model['depth']), rim_seen=True)


def box_centre(geometry):
    """Centre of the box's bottom contour, on its floor, in the camera frame."""
    return geometry.bounds.mean(axis=1) @ geometry.axes - geometry.offset * geometry.normal


def displacement(a, b):
    """(shift of the floor centre in metres, turn of the long side in degrees) from box a to box b.

    Both boxes should be held to a model; returns None when their floors differ (not the same bin).
    """
    if (float(np.clip(a.normal @ b.normal, -1., 1.)) < math.cos(math.radians(8.)) or
            abs(a.offset - b.offset) > .03):
        return None
    shift = box_centre(b) - box_centre(a)
    shift -= b.normal * (b.normal @ shift)
    long_a = a.axes[int(np.argmax(np.ptp(a.top, axis=1)))]
    long_b = b.axes[int(np.argmax(np.ptp(b.top, axis=1)))]
    turn = math.degrees(math.acos(float(np.clip(abs(long_a @ long_b), 0., 1.))))
    return float(np.linalg.norm(shift)), turn


def drop_edges(xyz, valid, up, step=2):
    """Cells where the view drops: (edge mask, 3-D direction of the drop, fall height).

    A cell is an edge when a neighbour `step` cells away (4 directions) is lower by RIM_DROP, or
    has no reading (then the direction is toward it in the image and the fall is unknown:
    infinite). The image border is not a drop.
    """
    height = np.where(valid, xyz @ up, -np.inf)
    rows, cols = height.shape
    edge = np.zeros(valid.shape, bool)
    toward = np.zeros(xyz.shape)
    fall = np.zeros(valid.shape)
    for dr, dc in ((step, 0), (-step, 0), (0, step), (0, -step)):
        target = (slice(max(-dr, 0), rows + min(-dr, 0)), slice(max(-dc, 0), cols + min(-dc, 0)))
        source = (slice(max(dr, 0), rows + min(dr, 0)), slice(max(dc, 0), cols + min(dc, 0)))
        neighbour = np.full(height.shape, np.nan)
        neighbour[target] = height[source]
        with np.errstate(invalid='ignore'):
            drop = valid & (neighbour < height - RIM_DROP) & ~edge
            fallen = height - neighbour
        direction = np.zeros(xyz.shape)
        direction[target] = np.where(valid[source][..., None], xyz[source] - xyz[target], [dc, dr, 0.])
        toward[drop], fall[drop] = direction[drop], fallen[drop]
        edge |= drop
    return edge, toward, fall


def line_pair(values, size, tolerance=.012, step=.005):
    """Centre c of two parallel lines at c -+ size/2 that the values lie on.

    Maximises the values near the lines, then the values between them (edges along the other
    sides run between the two lines). tolerance and step are in metres.
    """
    candidates = np.arange(values.min() - size / 2, values.max() + size / 2 + step, step)
    offsets = values[None, :] - candidates[:, None]
    near = (np.abs(np.abs(offsets) - size / 2) < tolerance).sum(axis=1)
    inside = (np.abs(offsets) <= size / 2 + tolerance).sum(axis=1)
    return float(candidates[int(np.argmax(near + .2 * inside))])


def fit_rectangle(coords, size, outward, tolerance=.012):
    """Fit a rectangle of the given size whose outer edge the 2-D points lie on.

    Returns (centre, points on each side as 2 x 2 counts, their extent along each side as 2 x 2).
    A point counts for a side only when the view drops outward there (`outward`: the direction
    of its drop); the rim's inner edge and the parts inside drop inward or in every direction.
    """
    centre = np.array([line_pair(coords[:, k], size[k]) for k in range(2)])
    for _ in range(6):
        rel = coords - centre
        off = np.abs(np.abs(rel) - size / 2)
        side = np.argmin(off, axis=1)
        rows = np.arange(len(rel))
        along_ok = np.abs(rel[rows, 1 - side]) <= size[1 - side] / 2 + tolerance
        out_ok = outward[rows, side] * np.sign(rel[rows, side]) > 0
        near = (off[rows, side] < 2 * tolerance) & along_ok & out_ok
        new = centre.copy()
        for k in range(2):
            on = near & (side == k)
            if on.sum() >= 5:
                new[k] = float(np.mean(coords[on, k] - np.sign(rel[on, k]) * size[k] / 2))
        if np.allclose(new, centre, atol=1e-4):
            break
        centre = new
    rel = coords - centre
    counts, extents = np.zeros((2, 2), int), np.zeros((2, 2))
    for k in range(2):
        for j, sign in ((0, -1.), (1, 1.)):
            on = ((np.abs(rel[:, k] - sign * size[k] / 2) < tolerance) & (outward[:, k] * sign > 0) &
                  (np.abs(rel[:, 1 - k]) <= size[1 - k] / 2 + tolerance))
            counts[k, j] = int(on.sum())
            extents[k, j] = float(np.ptp(rel[on, 1 - k])) if on.sum() >= 2 else 0.
    return centre, counts, extents


def measure_rim(depth, intrinsics, config, models, up, stamp=0.):
    """Known bin found from its rim alone: (BoxGeometry, model index, '') or (None, None, reason).

    For a bin filled to the top (no floor, hardly any wall in view): from above, the view drops
    at the outer edge of the rim to what lies around the bin. The outward drop edges at the
    most common height are fitted as a rectangle of a model's outer size (orientation from
    their straight runs); the model and framing whose sides gather the most edges wins. A side
    counts with edge along at least 40 % of it (and box_wall_min_length); at least one side per
    axis (a corner) fixes the bin. The floor lies the model depth below the rim.
    """
    c = {**BOX_DEFAULTS, **config}
    xyz, valid = grid(depth, intrinsics, c)
    if valid.sum() < 300:
        return None, None, 'too few depth readings'
    up = np.asarray(up, float) / np.linalg.norm(up)
    edge, toward, fall = drop_edges(xyz, valid, up)
    # Off a bin's rim the view falls to what the bin stands on: most of the bin depth (off a pile
    # of parts inside a bin, only the pile's height). Only measured falls count: next to a cell
    # without a reading the fall is unknown, and any patch of readings would look like a bin.
    deep = np.isfinite(fall[edge]) & (fall[edge] >= .6 * min(model['depth'] for model in models))
    points, toward, fall = xyz[edge][deep].astype(float), toward[edge][deep], fall[edge][deep]
    if len(points) < 40:
        return None, None, 'no drop at a rim'
    heights = points @ up
    levels, counts = np.unique(np.floor(heights / .01), return_counts=True)
    level = float(np.median(heights[np.abs(np.floor(heights / .01) - levels[np.argmax(counts)]) <= 1]))
    at_rim = np.abs(heights - level) < .02
    points, toward, fall = points[at_rim], toward[at_rim], fall[at_rim]
    if len(points) < 40:
        return None, None, 'no drop at a rim'
    e1 = np.eye(3)[int(abs(up[0]) > .9)]
    e1 = e1 - up * (up @ e1)
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)
    flat = np.stack([points @ e1, points @ e2], axis=1)
    angle = orientation(*flat.T)
    coords = rotate(flat, angle)
    outward = rotate(np.stack([toward @ e1, toward @ e2], axis=1), angle)
    best = None
    for index, model in enumerate(models):
        deep = fall >= .6 * model['depth']
        if deep.sum() < 40:
            continue
        for dims in ((0, 1), (1, 0)):
            size = np.array([model['outer'][dims[0]], model['outer'][dims[1]]])
            centre, near, extents = fit_rectangle(coords[deep], size, outward[deep])
            sides = extents >= np.maximum(c['box_wall_min_length'], .4 * size[::-1])[:, None]
            if not (sides.any(axis=1).all()):
                continue      # at least a corner: one side along each axis
            score = int(near[sides].sum())
            if best is None or score > best[0]:
                best = (score, index, dims, centre, sides)
    if best is None or best[0] < 40:
        return None, None, 'no rim of a known bin'
    _, index, dims, centre, sides = best
    model = models[index]
    a = math.cos(angle) * e1 + math.sin(angle) * e2
    axes = np.stack([a, np.cross(up, a)])
    bounds, top = np.zeros((2, 2)), np.zeros((2, 2))
    for k in range(2):
        floor, rim = model['floor'][dims[k]], model['rim'][dims[k]]
        bounds[k] = centre[k] - floor / 2, centre[k] + floor / 2
        top[k] = centre[k] - rim / 2, centre[k] + rim / 2
    walls = np.where(sides, MEASURED, 0)
    seen = np.where(walls > 0, stamp, -np.inf)
    return (BoxGeometry(up, float(model['depth'] - level), axes, bounds, walls, float(model['depth']), seen, top,
                        True), index, '')


class BoxTracker:
    """The bin over frames, from the floor-first, wall-first and rim searches (see the module docstring).

    The box is held to a known bin's size once that type is probable enough. update() is cheap
    enough to run on every frame. config: BOX_DEFAULTS and MODEL_DEFAULTS keys plus min_z,
    max_z, roi; models: known bin types (BIN_MODELS format).
    """

    measure = staticmethod(lambda *args: measure_bin(*args))   # measures one frame

    def __init__(self, config, models=BIN_MODELS):
        # The frame being judged in update(): its intrinsics and image shape (repair), and its
        # camera pose (upright rule). Not cleared by reset(), since update() may reset after setting them.
        self._intrinsics = self._shape = self._camera = None
        self.models = [dict(model) for model in models]
        self.config = {**BOX_DEFAULTS, **MODEL_DEFAULTS, **config}
        self.reset()

    def reset(self):
        """Forget the bin, its type evidence and any relocation candidate."""
        self.geometry, self.camera, self.stamp = None, None, None
        self.evidence = np.zeros(len(self.models))   # discounted log-likelihood of each bin type
        self.frames = 0                                # frames with evidence
        self.locked = None                             # index of the bin type the box is held to
        self.candidate, self.candidate_frames, self.candidate_stamp = None, 0, None

    def probabilities(self):
        """Normalised probability of each known bin type."""
        weights = np.exp(self.evidence - self.evidence.max())
        return weights / weights.sum()

    def confidence(self):
        """(type name, probability) of the box: the held bin, else the most probable bin; (None, 0.) without evidence."""
        if self.locked is None and not self.frames:
            return None, 0.
        p = self.probabilities()
        index = self.locked if self.locked is not None else int(np.argmax(p))
        return self.models[index]['name'], float(p[index])

    def label(self):
        """Prefix of the box status line: bin type, confidence and whether the box is held to that bin yet."""
        name, p = self.confidence()
        if self.locked is not None:
            return f'{name} bin {p:.0%} (held to its size): '
        if name is None:
            return ''
        c = self.config
        if p < c['min_box_confidence']:
            why = f"under min_box_confidence {c['min_box_confidence']:.0%}"
        else:
            why = f"{self.frames} of {c['box_model_lock_frames']} frames"
        return f'{name} bin? {p:.0%} ({why}; not the bin yet): '

    # Upright rule
    def tilt(self, geometry):
        """Angle (deg) between the box floor normal and the vertical (+z) of the camera pose's parent frame.

        Uses this frame's camera pose (parent <- camera optical); None without a pose.
        """
        if self._camera is None or geometry is None:
            return None
        normal = self._camera[:3, :3] @ np.asarray(geometry.normal, float)
        normal /= np.linalg.norm(normal)
        return float(np.degrees(np.arccos(np.clip(normal[2], -1., 1.))))

    # Repair of boxes made too wide by a wall outside the image
    def wall_in_image(self, geometry, k, j):
        """Whether the rim edge of wall (k, j) projects into the image (partly seen); None when unknown."""
        if self._intrinsics is None or self._shape is None:
            return None
        height, width = self._shape
        other = 1 - k
        ends = []
        for t in geometry.top[other]:
            flat = np.zeros(2)
            flat[k], flat[other] = geometry.top[k, j], t
            # Heights are measured along the floor normal from the camera: the rim lies at rim - offset.
            ends.append(flat @ geometry.axes + (geometry.rim - geometry.offset) * geometry.normal)
        points = np.linspace(ends[0], ends[1], 9)
        if np.any(points[:, 2] <= 0):
            return False
        uv = self._intrinsics.project(points)
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < width) & (uv[:, 1] >= 0) & (uv[:, 1] < height)
        return bool(inside.any())

    def repair(self, measured, stamp, prior):
        """The measured box, or a repaired one (see the module docstring).

        A wall outside the image that makes the box too wide for every known bin is dropped, and
        the box is completed to the size of the known bin that fits it best.
        """
        c = self.config
        if measured is None or not c['box_model_repair'] or not self.models:
            return measured
        sigma, gate = c['box_model_sigma'], c['box_model_gate']
        if any(possible for _, _, possible in (model_fit(measured, m, sigma, gate) for m in self.models)):
            return measured
        walls = measured.walls.copy()
        for k in range(2):
            if not (measured.walls[k] == MEASURED).all():
                continue
            too_wide = all(min(side_error(measured, k, m, side, measured_only=True)[0] for side in (0, 1)) > gate * sigma
                           for m in self.models)
            seen = [self.wall_in_image(measured, k, j) for j in range(2)]
            if too_wide and seen.count(True) == 1 and seen.count(False) == 1:
                walls[k, seen.index(False)] = 0
        if (walls == measured.walls).all():
            return measured
        # A dropped wall gives no size: it collapses onto the seen one (otherwise its wrong extent
        # would decide which way round the bin lies when it is completed).
        bounds, top = measured.bounds.copy(), measured.top.copy()
        for k, j in zip(*np.nonzero((walls == 0) & (measured.walls > 0))):
            bounds[k, j], top[k, j] = bounds[k, 1 - j], top[k, 1 - j]
        repaired = replace(measured, walls=walls, bounds=bounds, top=top,
                           seen=np.where(walls > 0, measured.seen, -np.inf))
        # Each known bin completes the box to its own size and the completion that fits its bin best
        # is kept; the dropped wall is completed from the bin size, so it is held, not measured.
        best, best_key = None, None
        for model in self.models:
            completed = snap(repaired, model, stamp, reference=prior)
            likelihood, _, possible = model_fit(completed, model, sigma, gate)
            key = (bool(possible), float(likelihood))
            if best is None or key > best_key:
                best, best_key = completed, key
        if best is not None:
            repaired = replace(best, walls=np.where(walls > 0, best.walls, HELD))
        return repaired

    # Type evidence and holding
    def judge(self, measured, prior, stamp):
        """Judge a measured box: (box, '') when it can be the bin (and, once held, is this bin), else (None, reason).

        Adds the frame's evidence and holds the box to a bin type once sure of it. First applies the
        optional rules: a box that is not upright is dropped, one with a wall outside the image is
        repaired, and a frame measured along one side counts when the side fits the known bins.
        """
        c = self.config
        tilt = self.tilt(measured)
        if tilt is not None and tilt > c['box_max_tilt']:
            return None, f'box not upright ({tilt:.0f} deg from vertical): ignored; '
        measured = self.repair(measured, stamp, prior)
        fits = [model_fit(measured, model, c['box_model_sigma'], c['box_model_gate']) for model in self.models]
        if c['box_model_single_side'] and full_sides(measured) == 1:
            # A box measured along one side only is full evidence when exactly one known bin fits that
            # side: a side that fits several (one bin's width may equal another's length) says little
            # about which bin it is.
            able = [i for i, (_, sides, possible) in enumerate(fits) if possible and sides]
            # several bins fit that side: weak evidence with box_model_single_side_weight
            weight = 1. if len(able) == 1 else float(c['box_model_single_side_weight']) if len(able) > 1 else 0.
            if weight > 0.:
                # The evidence step below, for a one-sided frame; it may hold a box but never changes a held bin.
                self.evidence = c['box_model_memory'] * self.evidence + weight * np.log(np.maximum(
                    [likelihood for likelihood, _, _ in fits], 1e-3))
                self.frames += 1
                p = self.probabilities()
                best = int(np.argmax(p))
                if (self.locked is None and p[best] >= c['min_box_confidence'] and
                        self.frames >= c['box_model_lock_frames']):
                    self.locked, self.candidate, self.candidate_frames = best, None, 0
        if not any(possible for _, _, possible in fits):
            return None, 'no known bin has that size; '
        if full_sides(measured) == 2:
            # Full evidence only from boxes measured both ways: one side alone may fit more than one bin,
            # and the bin seen most often that way would win.
            self.evidence = (c['box_model_memory'] * self.evidence +
                             np.log(np.maximum([likelihood for likelihood, _, _ in fits], 1e-3)))
            self.frames += 1
            p = self.probabilities()
            best = int(np.argmax(p))
            # The gate: hold the box to the best bin once it is min_box_confidence probable; a held box
            # stays held below it until another bin reaches it.
            if (best != self.locked and p[best] >= c['min_box_confidence'] and
                    self.frames >= c['box_model_lock_frames']):
                self.locked, self.candidate, self.candidate_frames = best, None, 0
        if self.locked is None or prior is None:
            return measured, ''
        model = self.models[self.locked]
        if not fits[self.locked][2]:
            return None, f"not the size of the {model['name']} bin; "
        snapped = snap(measured, model, stamp, reference=prior)
        moved = displacement(snap(prior, model, stamp, reference=prior), snapped)   # the prior, held to the same model
        if moved is not None and moved[0] <= c['box_model_move'] and moved[1] <= c['box_model_turn']:
            self.candidate, self.candidate_frames = None, 0
            return measured, ''
        # Seen elsewhere: a wrong measurement, or the bin was moved (then it is seen there frame
        # after frame; a frame counts once, whether its box came from the walls or from the rim).
        again = self.candidate is not None and displacement(self.candidate, snapped)
        again = bool(again) and again[0] <= .02 and again[1] <= 5.
        if self.candidate_stamp != stamp:
            self.candidate_frames = self.candidate_frames + 1 if again else 1
        self.candidate, self.candidate_stamp = snapped, stamp
        if self.candidate_frames >= c['box_model_relocate_frames']:
            self.candidate, self.candidate_frames = None, 0
            return snapped, ''
        return None, 'held: a box seen elsewhere; '

    def update(self, depth, intrinsics, stamp, camera=None):
        """Process one depth frame and return the BoxBoundary of the bin in this camera frame.

        depth: H x W metres (optical frame); intrinsics: camera.Intrinsics; stamp: time in s;
        camera: optional 4 x 4 pose of the camera optical frame in a fixed (gravity-aligned)
        frame, used to move the held bin with the camera and for the upright rule.
        """
        c = self.config
        # The frame judge() looks at: the image (for repair) and the camera pose (for the upright rule).
        self._intrinsics, self._shape = intrinsics, None if depth is None else np.shape(depth)[:2]
        self._camera = None if camera is None else np.asarray(camera, float)
        if not c['box_boundary']:
            return BoxBoundary(status='box boundary disabled')
        if self.stamp is not None and stamp < self.stamp - 1.:
            self.reset()  # time went back (replayed recording)
        prior = self.geometry
        if camera is not None and self.camera is not None:
            motion = np.linalg.inv(camera) @ self.camera
            prior = prior.moved(motion) if prior is not None else None
            self.candidate = self.candidate.moved(motion) if self.candidate is not None else None
        if prior is not None:
            # A bin held to its size stays where it was when out of view; other walls are held for box_hold_time.
            alive = (prior.walls > 0) & ((stamp - prior.seen <= c['box_hold_time']) | (self.locked is not None))
            prior = replace(prior, walls=np.where(alive, HELD, 0)) if alive.any() else None
        measured, reason = self.measure(depth, intrinsics, c, prior, stamp)
        # Try the bin from its rim (filled to the top: no floor, hardly any wall) when the floor and
        # walls do not measure it both ways, or give a box that is not the bin.
        up = (camera[:3, :3].T @ np.array([0., 0., 1.]) if camera is not None else
              prior.normal if prior is not None else np.array([0., 0., -1.]))
        models = self.models if self.locked is None else [self.models[self.locked]]
        rim = None
        if self.models and full_sides(measured) < 2:
            rim = measure_rim(depth, intrinsics, c, models, up, stamp)[0]
            if full_sides(rim) > full_sides(measured):
                measured, reason, rim = rim, '', False
        if measured is not None:
            measured, reason = self.judge(measured, prior, stamp)
        if measured is None and self.models and rim is not False:
            rim = rim if rim is not None else measure_rim(depth, intrinsics, c, models, up, stamp)[0]
            judged = self.judge(rim, prior, stamp)[0] if rim is not None else None
            if judged is not None:
                measured, reason = judged, ''
        if measured is None:
            geometry = prior
        elif prior is None:
            geometry = measured
        else:
            smoothing = c['box_model_smoothing'] if self.locked is not None else c['box_smoothing']
            geometry = fuse(prior, measured, stamp, dict(c, box_smoothing=smoothing)) or measured
        if geometry is not None and self.locked is not None:
            geometry = snap(geometry, self.models[self.locked], stamp, reference=prior)
        self.geometry, self.stamp = geometry, stamp
        if camera is not None:
            self.camera = camera   # the last known pose: a frame without one leaves the bin in place
        note = (reason or '').rstrip('; ')
        if geometry is None:
            boundary = BoxBoundary(status=self.label() + (note or 'no box'))
        else:
            boundary = geometry.boundary(c)
            boundary.status = self.label() + (f'{note}; ' if measured is None and note else '') + boundary.status
        # known: held to a known bin's size (used by the max_outside_box check). Only such a box should
        # be reported as the bin, with its type and confidence.
        boundary.known = geometry is not None and self.locked is not None
        boundary.type, boundary.confidence = self.confidence()
        return boundary
