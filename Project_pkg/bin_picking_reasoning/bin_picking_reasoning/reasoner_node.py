"""Inference node: runs the Prolog rules over the knowledge base and stores what they derive.

Service ~/reason (std_srvs/Trigger), by default /bin_picking/reason:
  1. read all fluents of the knowledge base,
  2. derive new facts with the ontology and the task rules (bin_picking_rules.pl),
  3. insert the derived facts that are new and remove those that no longer hold.
"""
import os

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from std_srvs.srv import Trigger

from .knowledge_base import KnowledgeBase
from .prolog_engine import PrologEngine

# Fluent names produced by the rules (derived/3 and derived2/4 in bin_picking_rules.pl)
DERIVED_NAMES = {'isA', 'isEmpty', 'isFull', 'isTargetBin', 'isGoalBin', 'taskDone', 'blocked', 'free',
                 'crowded', 'isolated', 'avoid', 'graspable', 'pickCandidate', 'inContact', 'unstackFirst'}


class Reasoner(Node):

    def __init__(self):
        super().__init__('reasoner')
        knowledge = os.path.join(get_package_share_directory('bin_picking_reasoning'), 'knowledge')
        ontology = self.declare_parameter('ontology_file', os.path.join(knowledge, 'bin_picking.owl')).value
        rules = self.declare_parameter('rules_file', os.path.join(knowledge, 'bin_picking_rules.pl')).value
        data_dir = os.path.expanduser(self.declare_parameter('data_dir', '~/.ros/bin_picking').value)
        learned = self.declare_parameter('learned_rules_file', os.path.join(data_dir, 'learned_rules.pl')).value
        self.kb = KnowledgeBase(self,
                                self.declare_parameter('kb_get_service', '/kb/get_fluent_assertions').value,
                                self.declare_parameter('kb_update_service', '/kb/update_kb').value)
        self.engine = PrologEngine(ontology, rules, learned)
        self.written = None          # derived facts currently stored in the knowledge base
        self.create_service(Trigger, self.declare_parameter('service_name', '/bin_picking/reason').value,
                            self.reason)
        self.get_logger().info(f'Ontology {ontology} and rules {rules} loaded')

    def reason(self, _, response):
        try:
            learned = self.engine.refresh_learned_rules()
            facts = self.kb.facts()
            if self.written is None:
                self.written = {f for f in facts if f.name in DERIVED_NAMES}
            derived = self.engine.infer(facts)
            added, removed = self.kb.replace(self.written, derived)
            self.written = derived
            response.success = True
            response.message = (f'{len(derived)} facts derived ({added} new or changed, {removed} removed)'
                                f'{", learned rules active" if learned else ""}')
            self.get_logger().info(response.message)
        except Exception as error:
            response.success = False
            response.message = f'inference failed: {error}'
            self.get_logger().error(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = Reasoner()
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
