"""Part catalogue: object classes, their templates and per-class detector settings.

A part that looks the same after any rotation about an axis has an unobservable spin about
it: every fit settles at an arbitrary angle, so the reported frame turns although the part
does not. `symmetry_axis: auto` (the default) tests the principal axes of the template for
such an axis; an explicit [x, y, z] axis or `none` is used as given.
"""
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial import cKDTree

from .camera import rotation_about
from .registration import DEFAULTS, SCENE_KEYS
from .template import load_template

# Numeric target ids (e.g. a node parameter) mapped to class names; 0 searches every loaded class.
TARGET_IDS = {1: 'Screw', 2: 'PlasticPart', 3: 'AluminumCastPart', 4: 'Valve', 5: 'BlackSteelPlate'}

# Catalogue keys that are not detector settings.
TEMPLATE_KEYS = ('template', 'id_prefix', 'symmetry_axis', 'template_spacing',
                 'template_normal_radius')


@dataclass
class PartClass:
    """One catalogue entry: class name, template file and per-class detector overrides."""
    class_id: str
    template_path: str
    id_prefix: str
    symmetry_axis: np.ndarray = None
    template_spacing: float = .0005
    template_normal_radius: float = .0025
    overrides: dict = field(default_factory=dict)
    # Template already built while searching for the symmetry axis; reused once by load().
    preloaded: object = field(default=None, repr=False)

    def load(self):
        """Return the class Template (model frame, metres), reusing the preloaded one if present."""
        if self.preloaded is not None:
            template, self.preloaded = self.preloaded, None
            template.symmetry_axis = self.symmetry_axis
            return template
        return load_template(self.template_path, self.class_id, self.symmetry_axis,
                             spacing=self.template_spacing,
                             normal_radius=self.template_normal_radius)


def find_symmetry_axis(points, tolerance, angles_deg=range(15, 360, 15), samples=6000):
    """Principal axis (model frame, through the centroid) about which the surface maps onto itself.

    The mean nearest-neighbour distance after rotating by every tested angle must stay within
    tolerance (metres); returns the unit axis, or None when no axis qualifies.
    """
    points = np.asarray(points, float)
    if len(points) > samples:
        points = points[np.random.default_rng(0).choice(len(points), samples, replace=False)]
    centre = points.mean(axis=0)
    _, vectors = np.linalg.eigh(np.cov((points - centre).T))
    tree = cKDTree(points)
    best, best_error = None, np.inf
    for axis in vectors.T:
        error = max(np.mean(tree.query((points - centre) @ rotation_about(axis, np.radians(a)).T + centre)[0])
                    for a in angles_deg)
        if error < best_error:
            best, best_error = axis, error
    if best_error > tolerance:
        return None
    # Snap to a model axis when it is one (templates are expressed in the part's own axes).
    snapped = np.eye(3)[np.argmax(np.abs(best))]
    if abs(best @ snapped) > .995:
        best = snapped * np.sign(best @ snapped)
    return best / np.linalg.norm(best)


def id_prefixes(path):
    """Map {id_prefix: class_id} of a catalogue YAML, without loading any template.

    Detection ids ('alu_cast_3') and track ids ('alu_cast_t7') start with the id_prefix of
    their class.
    """
    spec = yaml.safe_load(Path(path).read_text()) or {}
    return {str(entry.get('id_prefix', class_id.lower())): class_id for class_id, entry in spec.items()}


def read_catalogue(path, models_dir=None, only=None, logger=None, defaults=DEFAULTS, scene_keys=SCENE_KEYS):
    """Read the classes of a catalogue YAML in file order; returns a list of PartClass.

    Template paths are relative to models_dir (default: the 'models' folder next to the
    catalogue's parent folder, i.e. <package>/models for <package>/config/parts.yaml).
    only restricts to the given class names. symmetry_axis may be auto (default), none or
    [x, y, z]. Keys are checked against the detector defaults and the shared scene keys.
    """
    path = Path(path)
    models_dir = Path(models_dir) if models_dir else path.parent.parent / 'models'
    spec = yaml.safe_load(path.read_text()) or {}
    classes = []
    for class_id, entry in spec.items():
        if only and class_id not in only:
            continue
        unknown = set(entry) - set(TEMPLATE_KEYS) - set(defaults)
        if unknown:
            raise ValueError(f'{path}: {class_id} has unknown keys {sorted(unknown)}')
        shared = set(entry) & set(scene_keys)
        if shared:
            raise ValueError(f'{path}: {class_id} sets scene keys {sorted(shared)}; '
                             'those are node parameters shared by all classes')
        template = Path(entry['template'])
        template = template if template.is_absolute() else models_dir / template
        spacing = float(entry.get('template_spacing', .0005))
        normal_radius = float(entry.get('template_normal_radius', .0025))
        axis = entry.get('symmetry_axis', 'auto')
        probe = None
        if isinstance(axis, str):
            if axis.lower() == 'none':
                axis = None
            elif axis.lower() == 'auto':
                probe = load_template(str(template), class_id, None, spacing=spacing, normal_radius=normal_radius)
                axis = find_symmetry_axis(probe.dense_points, tolerance=max(2 * spacing, .001))
                if logger:
                    logger(f'{class_id}: symmetry axis ' +
                           ('none found' if axis is None else f'{np.round(axis, 3).tolist()} (found in template)'))
            else:
                raise ValueError(f'{path}: {class_id} symmetry_axis must be auto, none or [x, y, z]')
        elif axis is not None:
            axis = np.array(axis, float)
            axis = axis if np.linalg.norm(axis) > 0 else None
        overrides = {k: (tuple(v) if isinstance(v, list) else v)
                     for k, v in entry.items() if k not in TEMPLATE_KEYS}
        classes.append(PartClass(class_id, str(template), entry.get('id_prefix', class_id.lower()),
                                         axis, spacing, normal_radius, overrides, preloaded=probe))
    if only and len(classes) != len(set(only)):
        missing = set(only) - {c.class_id for c in classes}
        raise ValueError(f'{path}: no classes named {sorted(missing)}')
    return classes
