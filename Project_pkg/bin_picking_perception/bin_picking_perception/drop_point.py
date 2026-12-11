"""Drop point: where to release a held part into a destination bin, from wrist depth frames.

Given depth frames of a camera looking into the bin and the bin geometry, the drop point is
the centre of the emptiest floor region of the bin, away from its walls, in world
coordinates, with a release height = highest floor point near that centre + drop_above_m.
No ROS dependencies.

Algorithm (measure, find_drop_point):
- The bin: entries describing the bin bottom and top contours in the world frame (the frame
  of box_boundary.world_box), converted to a BoxGeometry in the newest frame's optical frame
  (geometry_from_box_world). No bin search is done here. Known bin models only name the bin
  (bin_type).
- The floor: the per-pixel median depth of the newest `frames` still frames; each point gets
  its height above the bin floor plane (BoxGeometry normal / offset) and its position on the
  floor (axes). Only points inside the bottom contour shrunk by wall_margin_m and lower than
  rim - rim_clearance_m are kept, so the held part and the gripper above the rim are ignored.
- A grid of cell_m cells over the shrunk floor keeps the highest point of each cell; a cell
  without points is unknown and never free (occluded, e.g. under the held part). Free = known
  and lower than floor_tolerance_m above the floor. One binary opening removes speckle;
  connected free regions smaller than min_region_m2 are dropped.
- The centre: the free cell farthest from anything not free (distance transform; the border
  of the shrunk floor counts as a wall, so the centre keeps at least wall_margin_m + clearance
  from the walls); among the cells within one cell of that clearance, the one nearest the
  centroid of its region. The clearance must be at least min_clearance_m.
- The drop height: the highest cell within min(clearance, probe_radius_m) of the centre, in
  world z, + drop_above_m.
- A full bin (no free region): ok False, why 'no empty floor region', and the lowest area
  (fallback_*) instead: the window of about min_region_m2 whose highest known point is lowest.
  The caller decides what to do.

The answer is a dict (see blank) with these keys:

  ok                 bool    a drop point was found
  why                str     '' when ok, else the reason ('no empty floor region' for a full bin)
  detail             str     more on why (largest free patch, missing walls, ...)
  centre_world       [x,y,z] m, world frame: centre of the emptiest region, on the floor top there; None unless ok
  drop_z             float   m, world z to release at: floor_top_world_z + drop_above_m; None unless ok
  floor_top_world_z  float   m, world z of the highest floor-region point within the probe disc; None unless ok
  rim_z_world        float   m, world z of the bin rim over the centre (or over the bin centre without one)
  clearance_m        float   m, free radius around the centre (to the nearest part, unknown cell or wall margin)
  region_area_m2     float   m2, area of the free region holding the centre
  bin_type           str     the known bin whose floor matches the bin (e.g. small / medium / large), else None
  confidence         float   1 when a bin was given, else 0
  stamp              float   s, stamp of the newest frame used
  centre_cam         [x,y,z] m, centre_world in the optical frame of the newest frame
  floor_top_m        float   m, height of that highest point above the bin floor plane
  regions            int     number of free regions of at least min_region_m2
  free_area_m2       float   m2, their total area
  known_fraction     float   0..1, fraction of grid cells that saw the floor or something on it
  frames             int     frames in the median depth; tracked_frames: all still frames passed in
  world_frame        str     name of the frame of the *_world values (default 'world')
  fallback_world     [x,y,z] m: centre of the lowest area, at its highest point (full bin only, else None)
  fallback_drop_z    float   m: fallback_world z + drop_above_m
  fallback_height_m  float   m: that highest point above the bin floor
  fallback_area_m2   float   m2: area of the window examined

why, when not ok: 'no frames', 'bin not known' (no bin entries; detail: why), 'no bin',
'bin walls not all known', 'bin too small for the wall margin', 'no floor seen inside the
bin' (e.g. floor beyond max_z), 'no empty floor region' (full: see fallback_*),
'no region wide enough' (clearance below min_clearance_m).
"""
import math
import warnings

import numpy as np
from scipy import ndimage

from .box_boundary import BIN_MODELS, HELD, BoxGeometry, grid

# Drop point settings (lengths in metres, areas in m2).
DROP_DEFAULTS = dict(wall_margin_m=.03, rim_clearance_m=.01, cell_m=.005, min_cell_points=1,
                     floor_tolerance_m=.010, min_region_m2=.0036, probe_radius_m=.04, drop_above_m=.05,
                     drop_stride=1, min_clearance_m=.04)     # min_clearance_m: see find_drop_point
# Camera view used by the pure functions: whole image by default (roi as in camera.pixel_roi)
# and the accepted depth range in metres.
VIEW_DEFAULTS = dict(min_z=.2, max_z=.9, roi=None)
# Capture of one request: frames in the median, frame buffer, timeout and stillness limits (s, m, deg).
CAPTURE_DEFAULTS = dict(frames=6, buffer=12, timeout_s=3., max_age_s=1., still_shift_m=.002, still_turn_deg=.5)
BIN_NAME_TOLERANCE_M = .02      # bin_type: a known bin whose floor sides are within this of the measured bin (m)
# Failures that more frames may cure (a later bin message may provide the bin).
BIN_FAILURES = ('bin not known', 'no bin', 'bin walls not all known')
# Side names of BoxGeometry.walls in row-major order.
SIDES = ('a-', 'a+', 'b-', 'b+')


def blank(**values):
    """Answer dict with every key unknown (see the module docstring), updated with values."""
    answer = dict(ok=False, why='', detail='', centre_world=None, drop_z=None, floor_top_world_z=None,
                  rim_z_world=None, clearance_m=None, region_area_m2=None, bin_type=None, confidence=0.,
                  stamp=None, centre_cam=None, floor_top_m=None, regions=0, free_area_m2=0., known_fraction=0.,
                  frames=0, tracked_frames=0, world_frame='world', fallback_world=None, fallback_drop_z=None,
                  fallback_height_m=None, fallback_area_m2=None)
    answer.update(values)
    return answer


def rounded(value, digits=5):
    """Round a scalar or array to plain Python floats (list for arrays); None stays None."""
    if value is None:
        return None
    if np.ndim(value):
        return [round(float(v), digits) for v in np.ravel(value)]
    return round(float(value), digits)


def find_drop_point(geometry, depth, intrinsics, camera, config=None):
    """Drop point answer (see the module docstring) for one depth image and the bin in its camera frame.

    geometry: box_boundary.BoxGeometry in the optical frame of ``depth`` (None: no bin); depth:
    H x W optical z in metres (NaN unknown); intrinsics: camera.Intrinsics; camera: 4 x 4
    world_T_camera_optical; config: DROP_DEFAULTS / VIEW_DEFAULTS keys.
    """
    c = {**DROP_DEFAULTS, **VIEW_DEFAULTS, **(config or {})}
    if geometry is None:
        return blank(why='no bin')
    walls = np.asarray(geometry.walls)
    if not (walls > 0).all():
        missing = [side for side, state in zip(SIDES, walls.ravel()) if not state]
        return blank(why='bin walls not all known', detail=f'no wall at {", ".join(missing)}')
    camera = np.asarray(camera, float)
    rotation, translation = camera[:3, :3], camera[:3, 3]
    normal, offset = np.asarray(geometry.normal, float), float(geometry.offset)
    axes, rim = np.asarray(geometry.axes, float), float(geometry.rim)
    bounds = np.asarray(geometry.bounds, float)

    def place(ab, height):
        """(camera, world) point at in-floor coordinates ab and this height above the floor."""
        point = np.asarray(ab, float) @ axes + (height - offset) * normal
        return point, rotation @ point + translation

    margin, cell = float(c['wall_margin_m']), float(c['cell_m'])
    lo, hi = bounds[:, 0] + margin, bounds[:, 1] - margin
    middle = bounds.mean(axis=1)
    answer = blank(rim_z_world=rounded(place(middle, rim)[1][2]))
    if np.any(hi - lo < 2 * cell):
        answer.update(why='bin too small for the wall margin',
                      detail=f'floor {100 * (bounds[0, 1] - bounds[0, 0]):.0f} x '
                             f'{100 * (bounds[1, 1] - bounds[1, 0]):.0f} cm, wall_margin_m {margin}')
        return answer
    xyz, valid = grid(depth, intrinsics, {**c, 'box_stride': c['drop_stride']})
    height = xyz @ normal + offset
    coords = xyz @ axes.T
    inside = (valid & np.all((coords >= lo) & (coords < hi), axis=-1) &
              (height < rim - float(c['rim_clearance_m'])))
    shape = np.maximum(np.ceil((hi - lo) / cell).astype(int), 1)
    ij = np.minimum(np.floor((coords[inside] - lo) / cell).astype(int), shape - 1)
    flat = ij[:, 0] * shape[1] + ij[:, 1]
    top = np.full(shape[0] * shape[1], -np.inf)
    np.maximum.at(top, flat, height[inside])
    count = np.bincount(flat, minlength=top.size)
    top, count = top.reshape(shape), count.reshape(shape)
    known = count >= max(1, int(c['min_cell_points']))
    answer['known_fraction'] = rounded(known.mean(), 4)
    if not known.any():
        answer.update(why='no floor seen inside the bin',
                      detail='no depth between the walls under the rim (camera too far: max_z?)')
        return answer
    ii, jj = np.indices(shape)

    def cell_centre(i, j):
        """In-floor coordinates of the centre of grid cell (i, j)."""
        return lo + (np.array([i, j], float) + .5) * cell

    free = ndimage.binary_opening(known & (top < float(c['floor_tolerance_m'])), iterations=1)
    labels, n = ndimage.label(free)
    area = (ndimage.sum(free, labels, index=np.arange(1, n + 1)) * cell * cell) if n else np.zeros(0)
    big = np.isin(labels, 1 + np.nonzero(area >= float(c['min_region_m2']))[0]) & (labels > 0)
    if not big.any():
        largest = f'largest free patch {area.max() * 1e4:.0f} cm2' if n else 'no free cell'
        answer.update(why='no empty floor region',
                      detail=f'{largest}, min_region_m2 {float(c["min_region_m2"]) * 1e4:.0f} cm2')
        # The lowest area instead: the window of about min_region_m2 whose highest known point is lowest.
        side = 2 * int(round(math.sqrt(float(c['min_region_m2'])) / cell / 2)) + 1
        score = ndimage.maximum_filter(np.where(known, top, np.inf), size=side, mode='constant', cval=np.inf)
        if np.isfinite(score).any():
            i, j = np.unravel_index(int(np.argmin(score)), shape)
            level = float(score[i, j])
            world = place(cell_centre(i, j), level)[1]
            answer.update(fallback_world=rounded(world), fallback_drop_z=rounded(world[2] + c['drop_above_m']),
                          fallback_height_m=rounded(level), fallback_area_m2=rounded((side * cell) ** 2))
        return answer
    # Distance to the nearest cell that is not free floor; the grid border (the wall margin) counts
    # as one. A cell's distance is from its centre to the edge of that cell: half a cell less than
    # between the centres.
    distance = ndimage.distance_transform_edt(np.pad(big, 1))[1:-1, 1:-1]
    clearance = np.where(big, (distance - .5) * cell, 0.)
    best = np.unravel_index(int(np.argmax(clearance)), shape)
    member = labels == labels[best]
    ci, cj = ii[member].mean(), jj[member].mean()
    near_best = member & (clearance >= clearance[best] - cell)
    score = np.where(near_best, -((ii - ci) ** 2 + (jj - cj) ** 2), -np.inf)
    i, j = np.unravel_index(int(np.argmax(score)), shape)
    radius = float(clearance[i, j])
    if radius < float(c['min_clearance_m']):
        # A long narrow strip can pass min_region_m2 while a part (and the open gripper fingers
        # around it) does not fit: the widest free spot must leave min_clearance_m to the nearest part
        # or wall margin.
        answer.update(why='no region wide enough', clearance_m=rounded(radius),
                      detail=f'the widest free spot leaves {radius * 100:.1f} cm, at least '
                             f'{float(c["min_clearance_m"]) * 100:.1f} cm needed (min_clearance_m)')
        return answer
    centre_ab = cell_centre(i, j)
    # The highest floor point near the centre: the known cells within the free disc (at most probe_radius_m).
    probe = max(min(radius, float(c['probe_radius_m'])), .5 * cell)
    disc = known & (((ii - i) ** 2 + (jj - j) ** 2) * cell * cell <= probe * probe)
    disc[i, j] = known[i, j] or disc[i, j]
    cells = np.stack([ii[disc], jj[disc]], axis=-1)
    tops = top[disc]
    points = (lo + (cells + .5) * cell) @ axes + (tops - offset)[:, None] * normal
    world_z = points @ rotation[2] + translation[2]
    floor_top = float(tops.max())
    centre_cam, centre_world = place(centre_ab, floor_top)
    floor_top_world_z = float(max(world_z.max(), centre_world[2]))
    regions = np.unique(labels[big])
    answer.update(ok=True, centre_world=rounded(centre_world), centre_cam=rounded(centre_cam),
                  drop_z=rounded(floor_top_world_z + float(c['drop_above_m'])),
                  floor_top_world_z=rounded(floor_top_world_z), rim_z_world=rounded(place(centre_ab, rim)[1][2]),
                  clearance_m=rounded(radius), region_area_m2=rounded(area[labels[i, j] - 1], 6),
                  floor_top_m=rounded(floor_top), regions=int(len(regions)),
                  free_area_m2=rounded(area[regions - 1].sum(), 6))
    return answer


def geometry_from_box_world(entries, camera, stamp=0.):
    """BoxGeometry, in the optical frame of ``camera``, of a bin given in the world frame.

    entries: [{category, T (4 x 4 world_T_box), lo, hi (3,)}, ...] in the frame of
    box_boundary.world_box (origin on the floor at the centre of the bottom contour, z up).
    Uses the 'bin_bottom' contour, the 'bin_top' contour (the bottom one when missing) and the
    rim = bin_bottom hi z; every wall is HELD. camera: 4 x 4 world_T_camera_optical. Returns None
    without a bin_bottom entry.
    """
    by = {entry['category']: entry for entry in entries}
    bottom = by.get('bin_bottom')
    if bottom is None:
        return None
    box = np.linalg.inv(np.asarray(camera, float)) @ np.asarray(bottom['T'], float)
    axes, normal, origin = box[:3, :2].T.copy(), box[:3, 2].copy(), box[:3, 3]
    centre = axes @ origin
    lo, hi = np.asarray(bottom['lo'], float), np.asarray(bottom['hi'], float)
    top = by.get('bin_top', bottom)
    t_lo, t_hi = np.asarray(top['lo'], float), np.asarray(top['hi'], float)
    return BoxGeometry(normal=normal, offset=-float(normal @ origin), axes=axes,
                       bounds=centre[:, None] + np.stack([lo[:2], hi[:2]], axis=1),
                       walls=np.full((2, 2), HELD), rim=float(hi[2]), seen=np.full((2, 2), float(stamp)),
                       top=centre[:, None] + np.stack([t_lo[:2], t_hi[:2]], axis=1))


def bin_name(entries, models):
    """Name of the known bin whose inner floor sides match the bin_bottom entry (within BIN_NAME_TOLERANCE_M), else None."""
    bottom = next((entry for entry in entries if entry['category'] == 'bin_bottom'), None)
    if bottom is None:
        return None
    sides = sorted(float(v) for v in (np.asarray(bottom['hi'], float) - np.asarray(bottom['lo'], float))[:2])
    for model in models:
        if all(abs(a - b) <= BIN_NAME_TOLERANCE_M for a, b in zip(sides, sorted(model['floor']))):
            return model['name']
    return None


def measure(frames, intrinsics, config=None, models=BIN_MODELS, bin_world=None):
    """Drop point answer for still frames [(depth, world_T_camera, stamp s), ...], oldest first.

    bin_world: {'entries': [...] (see geometry_from_box_world), 'why': '' or why there is
    none}, or None when no bin is available. Uses the median depth of the newest
    config['frames'] frames and runs find_drop_point in the newest frame's camera frame.
    intrinsics: camera.Intrinsics; models: known bins used to name the bin.
    """
    c = {**DROP_DEFAULTS, **VIEW_DEFAULTS, **CAPTURE_DEFAULTS, **(config or {})}
    if not frames:
        return blank(why='no frames')
    _, camera, stamp = frames[-1]
    used = frames[-max(1, int(c['frames'])):]
    common = dict(stamp=rounded(stamp, 6), frames=len(used), tracked_frames=len(frames))
    entries = (bin_world or {}).get('entries') or []
    geometry = geometry_from_box_world(entries, camera, float(stamp)) if entries else None
    if geometry is None:
        why = (bin_world or {}).get('why') or 'no bin from the part detector'
        return blank(why='bin not known', detail=why, **common)
    common.update(bin_type=bin_name(entries, models), confidence=1.)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)      # all-NaN pixels stay NaN
        median = np.nanmedian(np.stack([np.asarray(f[0], np.float32) for f in used]), axis=0)
    answer = find_drop_point(geometry, median, intrinsics, camera, c)
    answer.update(common)
    if not answer['ok'] and not answer['detail']:
        answer['detail'] = "the part detector's bin"
    return answer


def motion(a, b):
    """(shift m, turn deg) between two world_T_camera poses."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    shift = float(np.linalg.norm(a[:3, 3] - b[:3, 3]))
    cosine = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1.) / 2.
    return shift, float(np.degrees(np.arccos(np.clip(cosine, -1., 1.))))


def still_run(cameras, shift=.002, turn=.5):
    """Number of the newest camera poses (newest last) that lie within shift m and turn deg of each other."""
    kept = []
    for camera in reversed(list(cameras)):
        if any(m[0] > shift or m[1] > turn for m in (motion(camera, other) for other in kept)):
            break
        kept.append(camera)
    return len(kept)


def spread(cameras):
    """(largest shift m, largest turn deg) between any two of the camera poses."""
    cameras = list(cameras)
    moves = [motion(a, b) for k, a in enumerate(cameras) for b in cameras[k + 1:]]
    return (max(m[0] for m in moves), max(m[1] for m in moves)) if moves else (0., 0.)


def bin_models(names, sizes):
    """Known bins from box_model_names and 7 sizes per name (as box_boundary.BIN_MODELS dicts).

    Sizes per name: rim short, long, inner floor short, long, depth, outer short, long (metres).
    Returns None when the counts do not match.
    """
    names, sizes = list(names), [float(v) for v in sizes]
    if not names or len(sizes) != 7 * len(names):
        return None
    return [dict(name=str(name), rim=tuple(sorted(sizes[7 * i:7 * i + 2])),
                 floor=tuple(sorted(sizes[7 * i + 2:7 * i + 4])), depth=sizes[7 * i + 4],
                 outer=tuple(sorted(sizes[7 * i + 5:7 * i + 7]))) for i, name in enumerate(names)]
