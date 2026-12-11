"""Learning node: chooses the part to pick from a bin, records the outcome of each pick and learns from it.

Service /bin_picking/select_part (SelectPart):
  candidates are the parts that the rules accept (pick_candidate/1, which includes the learned
  rules once they exist); they are ranked by the trained classifier, or by a fixed heuristic
  before training. When no part is accepted, a free part that lies on another one is proposed,
  else any free part that has not failed twice.
Topic /bin_picking/grasp_outcome (GraspOutcome):
  each outcome is stored with the features the part had when it was selected, building the
  dataset used by train_part_selector.
Service /bin_picking/learn (std_srvs/Trigger):
  trains the decision tree again with the installed dataset and the recorded picks and answers with
  its evaluation. It is also trained at start-up when there is no tree yet.
Topic /bin_picking/part_selection (std_msgs/String, latched):
  JSON trace of the last selection for the tree viewer: the parts of the bin, why the rules
  rejected some of them, the features and score of each candidate, the trained decision tree and
  the path of each candidate through it.
"""
import json
import os
import pickle

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ament_index_python.packages import get_package_share_directory

from bin_picking_interfaces.msg import GraspOutcome
from bin_picking_interfaces.srv import SelectPart

from .features import FEATURES, HEURISTIC_WEIGHTS, append_sample, heuristic_score, part_features
from .knowledge_base import KnowledgeBase
from .prolog_engine import PrologEngine, quote
from .train_part_selector import default_datasets, train_report


class PartSelector(Node):

    def __init__(self):
        super().__init__('part_selector')
        knowledge = os.path.join(get_package_share_directory('bin_picking_reasoning'), 'knowledge')
        ontology = self.declare_parameter('ontology_file', os.path.join(knowledge, 'bin_picking.owl')).value
        rules = self.declare_parameter('rules_file', os.path.join(knowledge, 'bin_picking_rules.pl')).value
        data_dir = os.path.expanduser(self.declare_parameter('data_dir', '~/.ros/bin_picking').value)
        self.learned_rules_file = self.declare_parameter(
            'learned_rules_file', os.path.join(data_dir, 'learned_rules.pl')).value
        self.model_file = self.declare_parameter('model_file', os.path.join(data_dir, 'part_selector.pkl')).value
        self.dataset_file = self.declare_parameter('dataset_file', os.path.join(data_dir, 'pick_dataset.csv')).value
        self.record = self.declare_parameter('record_dataset', True).value

        self.data_dir = data_dir
        self.model, self.model_mtime = None, None
        if self.refresh_model() is None or not os.path.isfile(self.learned_rules_file):
            self.learn(Trigger.Request(), Trigger.Response())

        self.kb = KnowledgeBase(self,
                                self.declare_parameter('kb_get_service', '/kb/get_fluent_assertions').value,
                                self.declare_parameter('kb_update_service', '/kb/update_kb').value)
        self.engine = PrologEngine(ontology, rules, self.learned_rules_file)
        self.selected = {}           # part name -> (bin name, features when it was selected)

        self.trace_pub = self.create_publisher(
            String, self.declare_parameter('trace_topic', '/bin_picking/part_selection').value,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        group = MutuallyExclusiveCallbackGroup()
        self.create_service(SelectPart, self.declare_parameter('service_name', '/bin_picking/select_part').value,
                            self.select, callback_group=group)
        self.create_service(Trigger, self.declare_parameter('learn_service', '/bin_picking/learn').value,
                            self.learn, callback_group=group)
        self.create_subscription(GraspOutcome,
                                 self.declare_parameter('outcome_topic', '/bin_picking/grasp_outcome').value,
                                 self.store_outcome, 10, callback_group=group)

    def learn(self, _, response):
        """Train the decision tree; the new rules and classifier are used from the next request on."""
        try:
            response.success, response.message = train_report(default_datasets(self.dataset_file), self.data_dir)
            self.get_logger().info(f'Decision tree trained:\n{response.message}')
        except Exception as error:
            response.success, response.message = False, f'training failed: {error}'
            self.get_logger().error(response.message)
        return response

    def refresh_model(self):
        """(Re)load the trained classifier when its file appeared or changed."""
        path = self.model_file
        mtime = os.path.getmtime(path) if os.path.isfile(path) else None
        if mtime != self.model_mtime:
            self.model = None
            if mtime is not None:
                with open(path, 'rb') as stream:
                    stored = pickle.load(stream)
                if stored.get('features') == FEATURES:
                    self.model = stored['model']
                else:
                    self.get_logger().warn(f'{path} was trained with other features, ignoring it')
            self.model_mtime = mtime
        return self.model

    def success_probability(self, features):
        model = self.refresh_model()
        if model is None or 1 not in model.classes_:
            return None
        return float(model.predict_proba([features])[0][list(model.classes_).index(1)])

    def select(self, request, response):
        try:
            facts = self.kb.facts()
            with self.engine.lock:
                learned = self.engine.refresh_learned_rules()
                self.engine.set_facts(facts)
                bin_name = quote(request.bin_name)
                parts = self.engine.solutions(f'pick_candidate(P), in_bin(P, {bin_name})', 'P')
                source = 'learned rules' if learned else 'rules'
                if not parts:
                    parts = self.engine.solutions(f'in_bin(Q, {bin_name}), unstack_first(Q, P)', 'P')
                    source = 'unstacking'
                if not parts:
                    parts = self.engine.solutions(rf'free(P), in_bin(P, {bin_name}), \+ avoid(P)', 'P')
                    source = 'free parts'
                features = {p: part_features(self.engine, p) for p in parts}
                rejected = self.rejections(bin_name, parts, learned)
        except Exception as error:
            response.success = False
            response.message = f'selection failed: {error}'
            self.get_logger().error(response.message)
            return response

        if not parts:
            response.success = False
            response.message = f'no part to pick in {request.bin_name}'
            self.publish_trace(request.bin_name, source, None, '', {}, {}, rejected)
            return response

        probabilities = {p: self.success_probability(f) for p, f in features.items()}
        if all(v is not None for v in probabilities.values()):
            best = max(parts, key=lambda p: (probabilities[p], heuristic_score(features[p])))
            response.probability = probabilities[best]
            ranking = 'classifier'
        else:
            best = max(parts, key=lambda p: heuristic_score(features[p]))
            response.probability = -1.0
            ranking = 'heuristic'

        self.selected[best] = (request.bin_name, features[best])
        self.publish_trace(request.bin_name, source, best, ranking, features, probabilities, rejected)
        response.success = True
        response.part_name = best
        response.message = f'{best} chosen among {len(parts)} parts ({source}, {ranking} ranking)'
        self.get_logger().info(response.message)
        return response

    def rejections(self, bin_name, candidates, learned):
        """Parts of a bin that are not candidates, each with the rules that rejected it.
        The engine must hold the current facts (called under its lock)."""
        def holds(goal):
            return bool(self.engine.solutions(f'({goal}), X = 1', 'X'))

        checks = [('blocked by another part', 'blocked({p})'),
                  ('lying on its side', "kb_fact(onSide, {p}, true)"),
                  ('failed twice', 'avoid({p})'),
                  ('no collision-free grasp', "kb_fact(hasFreeGrasp, {p}, false)")]
        if learned:
            checks.append(('rejected by the learned rules', r'\+ learned_pickable({p})'))
        rejected = {}
        for part in self.engine.solutions(f'in_bin(P, {bin_name})', 'P'):
            if part in candidates:
                continue
            p = quote(part)
            rejected[part] = [reason for reason, goal in checks if holds(goal.format(p=p))] or ['not graspable']
        return rejected

    def publish_trace(self, bin_name, source, chosen, ranking, features, probabilities, rejected):
        """JSON trace of a selection for the tree viewer (see the module docstring)."""
        model = self.refresh_model()
        candidates = []
        for part, values in features.items():
            entry = {'part': part, 'features': dict(zip(FEATURES, values)),
                     'score': heuristic_score(values), 'probability': probabilities.get(part)}
            if model is not None:
                entry['path'] = [int(n) for n in model.decision_path([values]).indices]
            candidates.append(entry)
        trace = {'stamp': self.get_clock().now().nanoseconds * 1e-9, 'bin': bin_name, 'source': source,
                 'ranking': ranking, 'chosen': chosen, 'candidates': candidates, 'rejected': rejected,
                 'heuristic_weights': HEURISTIC_WEIGHTS, 'tree': tree_structure(model)}
        self.trace_pub.publish(String(data=json.dumps(trace)))

    def store_outcome(self, msg):
        if not self.record:
            return
        bin_name, features = self.selected.pop(msg.part_name, (msg.bin_name, None))
        if features is None:
            try:
                facts = self.kb.facts()
                with self.engine.lock:
                    self.engine.set_facts(facts)
                    features = part_features(self.engine, msg.part_name)
            except Exception as error:
                self.get_logger().error(f'outcome of {msg.part_name} not stored: {error}')
                return
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        append_sample(self.dataset_file, stamp, msg.part_name, bin_name, features, msg.success,
                      msg.failure_reason)
        self.get_logger().info(f'pick of {msg.part_name} stored ({"success" if msg.success else msg.failure_reason})')


def tree_structure(model):
    """Nodes of a trained decision tree as dicts (None without a model): split feature and threshold
    (None for leaves), children, samples and the fraction of successful picks."""
    if model is None:
        return None
    t = model.tree_
    positive = list(model.classes_).index(1) if 1 in model.classes_ else None
    nodes = []
    for i in range(t.node_count):
        leaf = t.children_left[i] == t.children_right[i]
        counts = t.value[i][0]
        nodes.append({'id': i, 'feature': None if leaf else FEATURES[t.feature[i]],
                      'threshold': None if leaf else float(t.threshold[i]),
                      'left': int(t.children_left[i]), 'right': int(t.children_right[i]),
                      'samples': int(t.n_node_samples[i]),
                      'success': float(counts[positive] / counts.sum()) if positive is not None else 0.0})
    return {'nodes': nodes}


def main(args=None):
    rclpy.init(args=args)
    node = PartSelector()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
