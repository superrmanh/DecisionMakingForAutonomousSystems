"""Object templates: mesh I/O, surface sampling, normal estimation and visibility."""
from dataclasses import dataclass
import json
import struct

import numpy as np
from scipy.spatial import cKDTree

from . import native
from .camera import unity_to_ros


def read_glb_mesh(path):
    """Read all triangles of a binary glTF (.glb) file; returns (vertices N x 3, faces M x 3).

    Vertices are in metres, in the left-handed axes expected by camera.unity_to_ros: glTF is
    right-handed and the importer convention negates x, which also reverses the triangle
    winding; after conversion to ROS axes (glb_to_ros_mesh) the triangles keep the outward
    glTF winding.
    """
    data = open(path, 'rb').read()
    if data[:4] != b'glTF':
        raise ValueError(f'{path} is not a binary glTF file')
    json_length = struct.unpack_from('<I', data, 12)[0]
    document = json.loads(data[20:20 + json_length])
    offset = 20 + json_length
    binary_length = struct.unpack_from('<I', data, offset)[0]
    binary = data[offset + 8:offset + 8 + binary_length]

    def accessor(index):
        spec = document['accessors'][index]
        view = document['bufferViews'][spec['bufferView']]
        kinds = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}
        widths = {'SCALAR': 1, 'VEC3': 3}
        dtype = np.dtype(kinds[spec['componentType']])
        width = widths[spec['type']]
        stride = view.get('byteStride', dtype.itemsize * width)
        start = view.get('byteOffset', 0) + spec.get('byteOffset', 0)
        array = np.ndarray((spec['count'], width), dtype=dtype, buffer=binary, offset=start,
                           strides=(stride, dtype.itemsize))
        return array.astype(np.float64 if dtype.kind == 'f' else np.int64)

    def local_matrix(node):
        if 'matrix' in node:
            return np.array(node['matrix'], dtype=float).reshape(4, 4).T
        result = np.eye(4)
        x, y, z, w = node.get('rotation', [0, 0, 0, 1])
        result[:3, :3] = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        result[:3, :3] *= np.array(node.get('scale', [1, 1, 1]))
        result[:3, 3] = node.get('translation', [0, 0, 0])
        return result

    vertices, faces = [], []

    def visit(index, parent):
        node = document['nodes'][index]
        world = parent @ local_matrix(node)
        if 'mesh' in node:
            for primitive in document['meshes'][node['mesh']]['primitives']:
                if primitive.get('mode', 4) != 4:
                    continue
                points = accessor(primitive['attributes']['POSITION'])
                points = points @ world[:3, :3].T + world[:3, 3]
                indices = (accessor(primitive['indices']).reshape(-1, 3) if 'indices' in primitive
                           else np.arange(len(points)).reshape(-1, 3))
                faces.append(indices + sum(len(v) for v in vertices))
                vertices.append(points)
        for child in node.get('children', []):
            visit(child, world)

    for root in document['scenes'][document.get('scene', 0)]['nodes']:
        visit(root, np.eye(4))
    if not vertices:
        raise ValueError(f'{path} has no triangle meshes')
    gltf = np.concatenate(vertices)
    unity = gltf * np.array([-1., 1., 1.])
    return unity, np.concatenate(faces)


def glb_to_ros_mesh(path):
    """Read a .glb mesh and return welded (vertices, faces) in the ROS model frame."""
    unity, faces = read_glb_mesh(path)
    # The two handedness flips (x negation, then unity_to_ros) cancel, so the glTF winding is kept.
    return weld(unity_to_ros(unity), faces)


def weld(vertices, faces, tolerance=1e-7):
    """Merge vertices closer than tolerance and drop degenerate faces; returns (vertices, faces)."""
    keys = np.round(vertices / tolerance).astype(np.int64)
    _, first, inverse = np.unique(keys, axis=0, return_index=True, return_inverse=True)
    faces = inverse.reshape(-1)[faces]
    keep = (faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])
    return vertices[first], faces[keep]


def write_ply(path, vertices, faces):
    """Write vertices (metres, model frame) and triangle faces as a binary little-endian PLY."""
    header = ('ply\nformat binary_little_endian 1.0\n'
              'comment Part template, model frame, metres\n'
              f'element vertex {len(vertices)}\nproperty float x\nproperty float y\nproperty float z\n'
              f'element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n')
    face_records = np.zeros(len(faces), dtype=[('n', 'u1'), ('i', '<i4', 3)])
    face_records['n'] = 3
    face_records['i'] = faces
    with open(path, 'wb') as stream:
        stream.write(header.encode('ascii'))
        stream.write(np.asarray(vertices, dtype='<f4').tobytes())
        stream.write(face_records.tobytes())


def read_ply(path):
    """Read a binary little-endian triangle PLY; returns (vertices N x 3 float, faces M x 3 int64)."""
    data = open(path, 'rb').read()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    header = data[:end].decode('ascii').splitlines()
    if 'format binary_little_endian 1.0' not in header:
        raise ValueError('Only binary little-endian PLY templates are supported')
    counts = {line.split()[1]: int(line.split()[2]) for line in header if line.startswith('element')}
    vertices = np.frombuffer(data, dtype='<f4', count=counts['vertex'] * 3, offset=end)
    faces = np.frombuffer(data, dtype=[('n', 'u1'), ('i', '<i4', 3)], count=counts['face'],
                          offset=end + counts['vertex'] * 12)
    if np.any(faces['n'] != 3):
        raise ValueError('Template faces must be triangles')
    return vertices.reshape(-1, 3).astype(float), faces['i'].astype(np.int64)


def sample_surface(vertices, faces, spacing, seed=0):
    """Area-uniform random samples on the mesh surface, about one per spacing^2 (metres)."""
    a, b, c = (vertices[faces[:, i]] for i in range(3))
    areas = .5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    count = max(1, int(np.ceil(areas.sum() / spacing ** 2)))
    random = np.random.default_rng(seed)
    chosen = random.choice(len(faces), size=count, p=areas / areas.sum())
    r1, r2 = random.random(count), random.random(count)
    root = np.sqrt(r1)
    weights = np.stack([1 - root, root * (1 - r2), root * r2], axis=1)
    return (weights[:, :1] * a[chosen] + weights[:, 1:2] * b[chosen] + weights[:, 2:] * c[chosen])


def fibonacci_directions(count):
    """count roughly uniform unit directions on the sphere (Fibonacci lattice), count x 3."""
    index = np.arange(count) + .5
    polar = np.arccos(1 - 2 * index / count)
    azimuth = np.pi * (1 + 5 ** .5) * index
    return np.stack([np.cos(azimuth) * np.sin(polar), np.sin(azimuth) * np.sin(polar),
                     np.cos(polar)], axis=1)


def orthographic_visibility(points, direction, cell, tolerance):
    """Boolean mask of points seen by an orthographic camera looking along -direction.

    cell is the raster size and tolerance the depth slack, both in metres.
    """
    direction = direction / np.linalg.norm(direction)
    helper = np.array([1., 0., 0.]) if abs(direction[0]) < .9 else np.array([0., 1., 0.])
    u = np.cross(direction, helper)
    u /= np.linalg.norm(u)
    v = np.cross(direction, u)
    height = points @ direction  # larger values are closer to the viewer
    grid = np.floor(np.stack([points @ u, points @ v], axis=1) / cell).astype(np.int64)
    grid -= grid.min(axis=0)
    shape = grid.max(axis=0) + 3
    front = np.full(shape, -np.inf)
    np.maximum.at(front, (grid[:, 0] + 1, grid[:, 1] + 1), height)
    # A 3 x 3 maximum filter closes gaps between random samples falling in neighbouring cells.
    padded = np.full((shape[0] + 2, shape[1] + 2), -np.inf)
    padded[1:-1, 1:-1] = front
    neighbourhood = np.max([padded[1 + du:shape[0] + 1 + du, 1 + dv:shape[1] + 1 + dv]
                            for du in (-1, 0, 1) for dv in (-1, 0, 1)], axis=0)
    return height >= neighbourhood[grid[:, 0] + 1, grid[:, 1] + 1] - tolerance


def pca_normals(points, query=None, neighbours=24, radius=None):
    """Unoriented surface normals from the covariance of the nearest neighbours.

    Returns (normals N x 3, valid mask); a normal is valid when at least 5 neighbours lie
    within radius (metres). Uses the native kernel when available.
    """
    if native.LIB is not None and len(points):
        return native.pca_normals(points, query, neighbours, radius)
    points = np.asarray(points, dtype=float)
    query = points if query is None else np.asarray(query, dtype=float)
    k = min(neighbours, len(points))
    distances, indices = cKDTree(points).query(query, k=k, workers=-1)
    if k == 1:
        distances, indices = distances[:, None], indices[:, None]
    weights = np.ones_like(distances) if radius is None else (distances <= radius).astype(float)
    weights[:, 0] = 1
    local = points[indices]
    centre = np.einsum('nk,nkd->nd', weights, local) / weights.sum(axis=1, keepdims=True)
    offset = (local - centre[:, None]) * weights[..., None]
    covariance = np.einsum('nki,nkj->nij', offset, offset)
    _, vectors = np.linalg.eigh(covariance)
    enough = weights.sum(axis=1) >= 5
    return vectors[:, :, 0], enough


def voxel_representatives(points, voxel):
    """Index of the point nearest to the centroid of each occupied voxel (voxel edge in metres)."""
    if native.LIB is not None:
        return native.voxel_representatives(points, voxel)
    keys = np.floor(points / voxel).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((len(counts), 3))
    np.add.at(sums, inverse, points)
    centroids = sums / counts[:, None]
    error = np.linalg.norm(points - centroids[inverse], axis=1)
    order = np.lexsort((error, inverse))
    first = np.ones(len(order), dtype=bool)
    first[1:] = inverse[order[1:]] != inverse[order[:-1]]
    return order[first]


@dataclass
class Template:
    """Rigid object model sampled for detection (model frame, metres)."""
    class_id: str
    vertices: np.ndarray
    faces: np.ndarray
    dense_points: np.ndarray       # visible surface samples at fine spacing
    dense_normals: np.ndarray      # outward unit normals of dense_points
    bbox_center: np.ndarray
    bbox_size: np.ndarray
    diameter: float
    symmetry_axis: np.ndarray = None

    def subsample(self, voxel):
        """Points and normals subsampled to one per voxel (metres)."""
        keep = voxel_representatives(self.dense_points, voxel)
        return self.dense_points[keep], self.dense_normals[keep]

    @property
    def corners(self):
        """The 8 corners of the axis-aligned model bounding box, 8 x 3."""
        signs = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], dtype=float)
        return self.bbox_center + signs * self.bbox_size / 2


def build_template(vertices, faces, class_id='Screw', spacing=.0005, normal_radius=.0025,
                   views=96, symmetry_axis=None, seed=0):
    """Build a Template by sampling the externally visible surface with outward normals.

    Internal faces (bores, overlapping mesh parts) are never hit by a depth ray, so only
    samples seen from at least one of `views` directions are kept. spacing and
    normal_radius are in metres; symmetry_axis is an optional model-frame axis.
    """
    samples = sample_surface(vertices, faces, spacing, seed)
    toward_viewers = np.zeros_like(samples)
    seen = np.zeros(len(samples), dtype=bool)
    for direction in fibonacci_directions(views):
        visible = orthographic_visibility(samples, direction, cell=1.5 * spacing,
                                          tolerance=1.5 * spacing)
        seen |= visible
        toward_viewers[visible] += direction
    samples, toward_viewers = samples[seen], toward_viewers[seen]
    normals, good = pca_normals(samples, neighbours=32, radius=normal_radius)
    normals[np.einsum('nd,nd->n', normals, toward_viewers) < 0] *= -1
    samples, normals = samples[good], normals[good]
    low, high = vertices.min(axis=0), vertices.max(axis=0)
    axis = None if symmetry_axis is None else np.asarray(symmetry_axis, float) / np.linalg.norm(symmetry_axis)
    return Template(class_id, vertices, faces, samples, normals, (low + high) / 2, high - low,
                    float(np.linalg.norm(high - low)), axis)


def load_template(path, class_id='Screw', symmetry_axis=None, spacing=.0005, normal_radius=.0025):
    """Load a PLY mesh (model frame, metres) and build its Template."""
    vertices, faces = read_ply(path)
    return build_template(vertices, faces, class_id=class_id, spacing=spacing,
                          normal_radius=normal_radius, symmetry_axis=symmetry_axis)


def main(args=None):
    """Command-line tool: convert a binary glTF (.glb) mesh into a ROS model-frame PLY template."""
    import argparse
    parser = argparse.ArgumentParser(description='Convert a binary glTF mesh into a ROS model-frame PLY template.')
    parser.add_argument('glb')
    parser.add_argument('ply')
    options = parser.parse_args(args)
    vertices, faces = glb_to_ros_mesh(options.glb)
    write_ply(options.ply, vertices, faces)
    size = vertices.max(axis=0) - vertices.min(axis=0)
    print(f'{options.ply}: {len(vertices)} vertices, {len(faces)} triangles, '
          f'size {size[0] * 1000:.2f} x {size[1] * 1000:.2f} x {size[2] * 1000:.2f} mm')
