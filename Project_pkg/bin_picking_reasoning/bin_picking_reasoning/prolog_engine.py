"""SWI-Prolog inference over the ontology, the task rules and the knowledge-base facts."""
import functools
import os
import threading

from pyswip import Prolog
from pyswip.core import _lib as swipl

from .knowledge_base import Fact


def quote(text):
    """Prolog quoted atom."""
    return "'" + str(text).replace('\\', '\\\\').replace("'", "\\'") + "'"


def run(prolog, goal):
    """Run a goal to completion, so that its query is closed at once."""
    return list(prolog.query(goal))


def prolog_call(method):
    """Run an engine method under the engine lock, from a thread with its own Prolog engine.

    SWI-Prolog only accepts queries from threads that are attached to it, and pyswip allows a
    single open query at a time; ROS executors call back from worker threads.
    """
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self.lock:
            if swipl.PL_thread_self() == -1:
                swipl.PL_thread_attach_engine(None)
            return method(self, *args, **kwargs)
    return wrapper


class PrologEngine:
    """Loads the ontology and the rules once; each call to infer() starts from fresh facts."""

    def __init__(self, ontology_file, rules_file, learned_rules_file=''):
        self.lock = threading.RLock()
        self.prolog = Prolog()
        self.learned_rules_file = learned_rules_file
        self.learned_mtime = None
        self._load(ontology_file, rules_file)
        self.refresh_learned_rules()

    @prolog_call
    def _load(self, ontology_file, rules_file):
        run(self.prolog, f'consult({quote(rules_file)})')
        run(self.prolog, f'rdf_load({quote(ontology_file)})')
        run(self.prolog, 'cache_ontology')

    def _all(self, template, goal):
        """Distinct solutions of a goal as instances of a template (lists become lists of strings)."""
        found = run(self.prolog, f'findall({template}, distinct({template}, ({goal})), Found)')[0]['Found']
        return [[str(v) for v in item] if isinstance(item, list) else str(item) for item in found]

    @prolog_call
    def refresh_learned_rules(self):
        """(Re)load the rules exported from the decision tree when the file appeared or changed.

        Returns True when the learned rules are active.
        """
        path = self.learned_rules_file
        mtime = os.path.getmtime(path) if path and os.path.isfile(path) else None
        if mtime == self.learned_mtime:
            return mtime is not None
        run(self.prolog, 'retractall(learned_pickable(_)), retractall(learned_rules_loaded)')
        if mtime is not None:
            run(self.prolog, f'consult({quote(path)}), assertz(learned_rules_loaded)')
        self.learned_mtime = mtime
        return mtime is not None

    @prolog_call
    def set_facts(self, facts):
        """Replace the knowledge-base facts seen by the rules."""
        run(self.prolog, 'retractall(kb_fact(_, _, _)), retractall(kb_fact2(_, _, _, _))')
        for f in facts:
            if len(f.params) == 1:
                run(self.prolog, f'assertz(kb_fact({quote(f.name)}, {quote(f.object)}, {quote(f.value)}))')
            elif len(f.params) == 2:
                run(self.prolog,
                    f'assertz(kb_fact2({quote(f.name)}, {quote(f.object)}, {quote(f.other)}, {quote(f.value)}))')

    @prolog_call
    def infer(self, facts):
        """All facts derived from the given knowledge-base facts, as a set of Fact."""
        self.set_facts(facts)
        derived = {Fact.unary(name, obj, value)
                   for name, obj, value in self._all('[N, O, V]', 'derived(N, O, V)')}
        derived |= {Fact.binary(name, obj, other, value)
                    for name, obj, other, value in self._all('[N, O, X, V]', 'derived2(N, O, X, V)')}
        return derived

    @prolog_call
    def solutions(self, goal, variable):
        """Values of one variable over all solutions of a goal, e.g. ('pick_candidate(P)', 'P')."""
        return list(dict.fromkeys(self._all(variable, goal)))

    @prolog_call
    def feature(self, name, part):
        """Numeric feature of a part as defined by feature/3 in the rules."""
        values = self._all('V', f'feature({quote(name)}, {quote(part)}, V)')
        return float(values[0]) if values else 0.0
