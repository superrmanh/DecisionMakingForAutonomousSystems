"""Feature vector of a part for the pick-success classifier, and the dataset file.

Feature values come from feature/3 of the Prolog rules, so the classifier and the exported
rules (tree_export.py) use exactly the same encoding.
"""
import csv
import os

# Order of the columns of the feature vector
FEATURES = ['inCorner', 'nearWall', 'inMiddle', 'onFloor', 'topMost', 'flat', 'tilted', 'onSide',
            'occluded', 'stableTrack', 'reachable', 'hasFreeGrasp', 'freeGraspRatio', 'obstructed',
            'obstructs', 'neighbourCount', 'contactCount', 'graspFailed']

LABEL = 'success'
COLUMNS = ['stamp', 'part', 'bin'] + FEATURES + [LABEL, 'failure_reason']


# Weights of the hand-written ranking used until a classifier has been trained
HEURISTIC_WEIGHTS = {'topMost': 2.0, 'flat': 1.5, 'stableTrack': 0.5, 'freeGraspRatio': 0.5,
                     'inMiddle': 0.5, 'tilted': -0.5, 'occluded': -1.0, 'inCorner': -1.0,
                     'nearWall': -0.5, 'obstructs': 0.5, 'neighbourCount': -0.3,
                     'contactCount': -0.3, 'graspFailed': -1.5}


def part_features(engine, part):
    """Feature vector of a part; the engine must hold the current knowledge-base facts."""
    return [engine.feature(name, part) for name in FEATURES]


def heuristic_score(features):
    """Preference of a part when no classifier is available; higher is easier to pick."""
    return sum(HEURISTIC_WEIGHTS.get(name, 0.0) * value for name, value in zip(FEATURES, features))


def append_sample(path, stamp, part, bin_name, features, success, failure_reason=''):
    """Add one labelled pick attempt to the dataset (CSV, created with a header if missing)."""
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    new_file = not os.path.isfile(path)
    with open(path, 'a', newline='') as stream:
        writer = csv.writer(stream)
        if new_file:
            writer.writerow(COLUMNS)
        writer.writerow([f'{stamp:.3f}', part, bin_name] + [f'{v:g}' for v in features]
                        + [int(bool(success)), failure_reason])


def load_dataset(path):
    """Feature matrix X (list of lists) and labels y (list of int) of a dataset file."""
    X, y = [], []
    with open(path, newline='') as stream:
        for row in csv.DictReader(stream):
            X.append([float(row[name]) for name in FEATURES])
            y.append(int(row[LABEL]))
    return X, y
