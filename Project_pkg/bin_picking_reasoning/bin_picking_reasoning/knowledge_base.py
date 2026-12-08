"""Client of the knowledge-base interface and a hashable representation of fluents."""
from dataclasses import dataclass
import threading

from rclpy.callback_groups import ReentrantCallbackGroup
from robot_swiss_knife_msgs.msg import Fluent, KnowledgeItem
from robot_swiss_knife_msgs.srv import GetFluentAssertions, UpdateKB


@dataclass(frozen=True)
class Fact:
    """A fluent: name, ordered (parameter name, parameter value) pairs and value.

    The knowledge base identifies a fluent by its name and parameters, so `key` is what two
    facts must share to refer to the same entry.
    """
    name: str
    params: tuple
    value: str

    @staticmethod
    def unary(name, obj, value='true'):
        """Fluent about one object, e.g. flat -- [ (Object, alucast_3) ] -- true."""
        return Fact(name, (('Object', obj),), str(value))

    @staticmethod
    def binary(name, obj, other, value='true'):
        """Fluent relating two objects, e.g. obstructedBy -- [ (Object, a), (Other, b) ] -- true."""
        return Fact(name, (('Object', obj), ('Other', other)), str(value))

    @property
    def key(self):
        return self.name, self.params

    @property
    def object(self):
        return dict(self.params).get('Object', '')

    @property
    def other(self):
        return dict(self.params).get('Other', '')

    def to_msg(self):
        msg = Fluent()
        msg.name = self.name
        msg.params = [KnowledgeItem(name=n, value=v) for n, v in self.params]
        msg.value = self.value
        return msg

    @staticmethod
    def from_msg(msg):
        return Fact(msg.name, tuple((p.name, p.value) for p in msg.params), msg.value)

    def __str__(self):
        params = ', '.join(f'({n}, {v})' for n, v in self.params)
        return f'{self.name} -- [ {params} ] -- {self.value}'


class KnowledgeBase:
    """Blocking access to the knowledge base from a node spun by a multi-threaded executor."""

    def __init__(self, node, get_service='/kb/get_fluent_assertions', update_service='/kb/update_kb',
                 timeout_s=5.0):
        self.node = node
        self.timeout_s = timeout_s
        group = ReentrantCallbackGroup()
        self.get_client = node.create_client(GetFluentAssertions, get_service, callback_group=group)
        self.update_client = node.create_client(UpdateKB, update_service, callback_group=group)

    def _call(self, client, request):
        if not client.wait_for_service(timeout_sec=self.timeout_s):
            raise RuntimeError(f'service {client.srv_name} is not available')
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.timeout_s):
            client.remove_pending_request(future)
            raise TimeoutError(f'no response from {client.srv_name}')
        return future.result()

    def facts(self, name=''):
        """All fluents of the knowledge base, or only those with the given name."""
        response = self._call(self.get_client, GetFluentAssertions.Request(name=name))
        return [Fact.from_msg(f) for f in response.fluents]

    def _update(self, operation, facts):
        facts = list(facts)
        if not facts:
            return True
        request = UpdateKB.Request(operation=operation, fluents=[f.to_msg() for f in facts])
        return self._call(self.update_client, request).success

    def insert(self, facts):
        """Insert fluents. The knowledge base matches fluents by name, parameters and value, so a
        new value of an existing fluent is added next to the old one: use replace() to change it."""
        return self._update(UpdateKB.Request.INSERT, facts)

    def remove(self, facts):
        """Remove fluents; each must match a stored one in name, parameters and value."""
        return self._update(UpdateKB.Request.REMOVE, facts)

    def replace(self, old, new):
        """Turn the fluents `old` (as stored before) into `new`: entries that disappeared or
        changed value are removed, then the new and changed ones are inserted.

        Returns the number of inserted fluents and the number of removed ones.
        """
        old_set, new_set = set(old), set(new)
        stale = [f for f in old_set if f not in new_set]
        added = [f for f in new_set if f not in old_set]
        if not self.remove(stale) or not self.insert(added):
            raise RuntimeError('the knowledge base rejected the update')
        return len(added), len(stale)

    def set_value(self, fact):
        """Store a one-value fluent, removing the values it had before."""
        stale = [f for f in self.facts(fact.name) if f.key == fact.key and f != fact]
        if not self.remove(stale) or not self.insert([fact]):
            raise RuntimeError('the knowledge base rejected the update')
