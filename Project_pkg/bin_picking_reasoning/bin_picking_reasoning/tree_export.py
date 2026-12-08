"""Translate a trained decision tree into Prolog clauses of learned_pickable/1."""
import numpy as np


def tree_to_prolog(tree, feature_names, threshold=0.5, header=''):
    """One clause per leaf whose predicted probability of success reaches the threshold.

    tree: fitted sklearn DecisionTreeClassifier with classes [0, 1].
    The conditions use feature/3 of bin_picking_rules.pl, e.g.
        learned_pickable(P) :- feature(flat, P, V1), V1 > 0.5, feature(neighbourCount, P, V2), V2 =< 2.5.
    """
    t = tree.tree_
    positive = list(tree.classes_).index(1) if 1 in tree.classes_ else None
    clauses = []

    def walk(node, conditions):
        if t.children_left[node] == t.children_right[node]:          # leaf
            counts = t.value[node][0]
            probability = counts[positive] / counts.sum() if positive is not None else 0.0
            if probability >= threshold:
                clauses.append((conditions, probability, int(round(t.n_node_samples[node]))))
            return
        name, limit = feature_names[t.feature[node]], float(t.threshold[node])
        walk(t.children_left[node], conditions + [(name, '=<', limit)])
        walk(t.children_right[node], conditions + [(name, '>', limit)])

    walk(0, [])
    lines = ['% Rules learned by a decision tree that predicts a successful pick.']
    if header:
        lines += [f'% {line}' for line in header.splitlines()]
    lines.append(':- discontiguous learned_pickable/1.')
    if not clauses:
        lines.append('learned_pickable(_) :- fail.')
    for conditions, probability, samples in clauses:
        body = []
        for i, (name, op, limit) in enumerate(conditions, start=1):
            body.append(f'feature({name}, P, V{i}), V{i} {op} {np.round(limit, 4):g}')
        lines.append(f'% leaf: P(success) = {probability:.2f}, {samples} samples')
        lines.append(f'learned_pickable(P) :- {", ".join(body) if body else "true"}.')
    return '\n'.join(lines) + '\n'
