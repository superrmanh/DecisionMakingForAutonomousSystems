"""Train the decision tree that predicts whether picking a part will succeed.

Reads the dataset recorded by the part selector, evaluates the tree with stratified
cross-validation, fits it on all samples and writes:
  part_selector.pkl   classifier used to rank the candidates,
  learned_rules.pl    the same tree as Prolog clauses of learned_pickable/1, loaded by the
                      reasoner and the part selector at their next request.
"""
import argparse
import os
import pickle
from datetime import datetime

import numpy as np
from sklearn.metrics import accuracy_score, confusion_matrix, f1_score, precision_score, recall_score
from sklearn.model_selection import StratifiedKFold, cross_val_predict
from sklearn.tree import DecisionTreeClassifier, export_text

from .features import FEATURES, load_dataset
from .tree_export import tree_to_prolog


def parse_args():
    default_dir = os.path.expanduser('~/.ros/bin_picking')
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--dataset', default=os.path.join(default_dir, 'pick_dataset.csv'))
    parser.add_argument('--output-dir', default=default_dir)
    parser.add_argument('--max-depth', type=int, default=4)
    parser.add_argument('--min-samples-leaf', type=int, default=3)
    parser.add_argument('--folds', type=int, default=5)
    parser.add_argument('--threshold', type=float, default=0.5,
                        help='minimum success probability of a leaf to become a learned rule')
    return parser.parse_args()


def evaluate(tree, X, y, folds):
    """Cross-validated predictions; folds are limited by the size of the smallest class."""
    folds = min(folds, int(np.bincount(y).min()))
    if folds < 2:
        print('Not enough samples of each class for cross-validation, skipping it')
        return
    predicted = cross_val_predict(tree, X, y, cv=StratifiedKFold(folds, shuffle=True, random_state=0))
    print(f'{folds}-fold cross-validation')
    print(f'  accuracy  {accuracy_score(y, predicted):.3f}')
    print(f'  precision {precision_score(y, predicted, zero_division=0):.3f}')
    print(f'  recall    {recall_score(y, predicted, zero_division=0):.3f}')
    print(f'  f1        {f1_score(y, predicted, zero_division=0):.3f}')
    matrix = confusion_matrix(y, predicted, labels=[0, 1])
    print('  confusion matrix (rows: true, columns: predicted; 0 failure, 1 success)')
    print(f'            0     1\n    0  {matrix[0, 0]:5d} {matrix[0, 1]:5d}\n    1  {matrix[1, 0]:5d} {matrix[1, 1]:5d}')


def main():
    args = parse_args()
    X, y = load_dataset(args.dataset)
    X, y = np.asarray(X), np.asarray(y, dtype=int)
    print(f'{len(y)} samples, {int(y.sum())} successful picks, {len(FEATURES)} features')
    if len(set(y.tolist())) < 2:
        print('The dataset needs both successful and failed picks')
        return

    tree = DecisionTreeClassifier(max_depth=args.max_depth, min_samples_leaf=args.min_samples_leaf,
                                  class_weight='balanced', random_state=0)
    evaluate(tree, X, y, args.folds)
    tree.fit(X, y)
    print(export_text(tree, feature_names=FEATURES))

    os.makedirs(args.output_dir, exist_ok=True)
    with open(os.path.join(args.output_dir, 'part_selector.pkl'), 'wb') as stream:
        pickle.dump({'features': FEATURES, 'model': tree}, stream)
    header = (f'Trained {datetime.now():%Y-%m-%d %H:%M} on {len(y)} samples, '
              f'max depth {args.max_depth}, leaf threshold {args.threshold}')
    rules_file = os.path.join(args.output_dir, 'learned_rules.pl')
    with open(rules_file, 'w') as stream:
        stream.write(tree_to_prolog(tree, FEATURES, args.threshold, header))
    print(f'Classifier and rules written to {args.output_dir}')


if __name__ == '__main__':
    main()
