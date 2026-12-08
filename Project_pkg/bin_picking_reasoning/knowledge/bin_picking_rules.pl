% Rules of the TIAGo bin-picking task.
%
% Facts come from two sources:
%   - the ontology (bin_picking.owl), loaded into the RDF store: classes, subclass hierarchy and
%     the individuals of the simulated environment;
%   - the knowledge base, asserted by the reasoner node before each inference run:
%       kb_fact(Name, Object, Value)          fluent with one parameter (Object)
%       kb_fact2(Name, Object, Other, Value)  fluent with two parameters (Object, Other)
%
% The reasoner node collects derived/3 and derived2/4 and writes them back to the knowledge base.
% After the ontology is loaded, cache_ontology/0 copies what the rules need from the RDF store into
% plain facts with local names, so the inference itself does not query the RDF store.
% Predicates that can be proven in several ways (e.g. an object mentioned by many fluents) return
% each solution once (distinct/2); otherwise the duplicates multiply through the rules.

:- use_module(library(semweb/rdf_db)).
:- use_module(library(lists)).
:- use_module(library(solution_sequences)).

:- rdf_register_prefix(bp, 'http://www.chalmers.se/ontologies/bin_picking.owl#').

:- dynamic kb_fact/3.
:- dynamic kb_fact2/4.
:- dynamic learned_pickable/1.
:- dynamic learned_rules_loaded/0.
:- dynamic onto_class/1.
:- dynamic onto_subclass/2.
:- dynamic onto_type/2.
:- dynamic onto_individual/1.

% ---------------------------------------------------------------------------------------------
% Ontology access
% ---------------------------------------------------------------------------------------------

% iri(?Local, ?IRI): local name of an ontology resource.
iri(Local, IRI) :- rdf_global_id(bp:Local, IRI).

% cache_ontology: classes, subclass closure, individuals and their types, read from the RDF store.
cache_ontology :-
    retractall(onto_class(_)),
    retractall(onto_subclass(_, _)),
    retractall(onto_type(_, _)),
    retractall(onto_individual(_)),
    forall(( rdf(ClassIRI, rdf:type, owl:'Class'), iri(Class, ClassIRI) ),
           assertz(onto_class(Class))),
    forall(( onto_class(Class), iri(Class, ClassIRI),
             rdf_reachable(ClassIRI, rdfs:subClassOf, SuperIRI), iri(Super, SuperIRI) ),
           assertz(onto_subclass(Class, Super))),
    forall(( rdf(ObjectIRI, rdf:type, owl:'NamedIndividual'), iri(Object, ObjectIRI) ),
           assertz(onto_individual(Object))),
    forall(( rdf(ObjectIRI, rdf:type, ClassIRI), iri(Object, ObjectIRI), iri(Class, ClassIRI),
             onto_class(Class) ),
           assertz(onto_type(Object, Class))).

% subclass_of(?Class, ?Super): Class is Super or one of its descendants (transitive, reflexive).
subclass_of(Class, Super) :- onto_subclass(Class, Super).

% Prefixes of object names created at runtime and the class of their instances.
name_prefix_class(alucast_, 'AlucastPart').
name_prefix_class(blue_bin, 'Bin').

% asserted_type(?Object, ?Class): class stated in the ontology or deduced from the object name.
asserted_type(Object, Class) :- onto_type(Object, Class).
asserted_type(Object, Class) :-
    known_object(Object),
    \+ ontology_individual(Object),
    name_prefix_class(Prefix, Class),
    atom_concat(Prefix, _, Object).

ontology_individual(Object) :- onto_individual(Object).

% instance_of(?Object, ?Class): Object belongs to Class through the class hierarchy.
instance_of(Object, Class) :-
    distinct(Object-Class, ( asserted_type(Object, Direct), subclass_of(Direct, Class) )).

% most_specific_class(+Object, -Class): asserted class without an asserted subclass.
most_specific_class(Object, Class) :-
    asserted_type(Object, Class),
    \+ (asserted_type(Object, Other), Other \== Class, subclass_of(Other, Class)).

% Fluents whose value is the name of another object.
object_valued(on).
object_valued(leftOf).
object_valued(rightOf).
object_valued(inBin).
object_valued(inCorner).
object_valued(nearWall).
object_valued(inMiddle).
object_valued(onFloor).
object_valued(topMost).

% Objects mentioned in the knowledge base.
known_object(Object) :- distinct(Object, mentioned(Object)).

mentioned(Object) :- kb_fact(_, Object, _).
mentioned(Object) :- kb_fact2(_, Object, _, _).
mentioned(Object) :- kb_fact2(_, _, Object, _).
mentioned(Object) :- object_valued(Name), kb_fact(Name, _, Object).

part(P) :- instance_of(P, 'AlucastPart').
bin(B) :- instance_of(B, 'Bin'), known_object(B).

% ---------------------------------------------------------------------------------------------
% Bin contents, bin states and bin roles
% ---------------------------------------------------------------------------------------------

in_bin(P, B) :- kb_fact(inBin, P, B), part(P), \+ kb_fact(picked, P, true).

inspected(B) :- kb_fact(inspected, B, true).

observed_full(B) :- bin(B), inspected(B), once(in_bin(_, B)).
observed_empty(B) :- bin(B), inspected(B), \+ in_bin(_, B).

other_bin(B, Other) :- bin(Other), Other \== B.

% A bin that has not been observed is assumed to hold the opposite of the observed one.
is_full(B) :- observed_full(B).
is_full(B) :- bin(B), \+ inspected(B), other_bin(B, Other), observed_empty(Other).
is_empty(B) :- observed_empty(B).
is_empty(B) :- bin(B), \+ inspected(B), other_bin(B, Other), observed_full(Other).

% Roles are kept once they are in the knowledge base, so the robot does not swap them when the
% source bin runs empty and the goal bin fills up.
is_target_bin(B) :- kb_fact(isTargetBin, B, true).
is_target_bin(B) :- \+ kb_fact(isTargetBin, _, true), is_full(B).
is_goal_bin(B) :- kb_fact(isGoalBin, B, true).
is_goal_bin(B) :- \+ kb_fact(isGoalBin, _, true), is_empty(B), \+ is_target_bin(B).

% The task is finished when the target bin has been observed empty.
task_done :- is_target_bin(B), observed_empty(B).

% ---------------------------------------------------------------------------------------------
% Relations between parts
% ---------------------------------------------------------------------------------------------

obstructed_by(P, Q) :- kb_fact2(obstructedBy, P, Q, true), in_bin(P, _), in_bin(Q, _).

% blocked(P): another part covers P from above.
blocked(P) :- in_bin(P, _), once(obstructed_by(P, _)).

% in_contact(P, Q): parts touch, either measured or implied by one covering the other.
in_contact(P, Q) :- distinct(P-Q, contact(P, Q)).

contact(P, Q) :- kb_fact2(touching, P, Q, true), in_bin(P, _), in_bin(Q, _).
contact(P, Q) :- obstructed_by(P, Q).
contact(P, Q) :- obstructed_by(Q, P).

neighbour_count(P, N) :-
    (   kb_fact(neighbourCount, P, Value), atom_number(Value, Count) -> N = Count ; N = 0 ).

crowded(P) :- in_bin(P, _), neighbour_count(P, N), N >= 3.
isolated(P) :- in_bin(P, _), neighbour_count(P, 0).

free(P) :- in_bin(P, _), \+ blocked(P).

% unstack_first(P, Q): Q lies on P and can be picked, so it has to go first.
unstack_first(P, Q) :- obstructed_by(P, Q), free(Q).

failures(P, N) :-
    (   kb_fact(graspFailed, P, Value), atom_number(Value, Count) -> N = Count ; N = 0 ).

avoid(P) :- in_bin(P, _), failures(P, N), N >= 2.

graspable(P) :- free(P), \+ kb_fact(onSide, P, true), \+ avoid(P),
                \+ kb_fact(hasFreeGrasp, P, false).

% pick_candidate(P): graspable and accepted by the learned rules when they are loaded.
pick_candidate(P) :-
    graspable(P),
    (   learned_rules_loaded -> once(learned_pickable(P)) ; true ).

% ---------------------------------------------------------------------------------------------
% Features of a part, shared with the decision tree (same names and encoding as features.py)
% ---------------------------------------------------------------------------------------------

boolean_feature(inCorner).
boolean_feature(nearWall).
boolean_feature(inMiddle).
boolean_feature(onFloor).
boolean_feature(topMost).
boolean_feature(flat).
boolean_feature(tilted).
boolean_feature(onSide).
boolean_feature(occluded).
boolean_feature(stableTrack).
boolean_feature(reachable).
boolean_feature(hasFreeGrasp).

flag(Goal, 1) :- call(Goal), !.
flag(_, 0).

% feature(+Name, +Part, -Value): numeric value of one feature of a part.
feature(Name, P, V) :- boolean_feature(Name), !,
    flag((kb_fact(Name, P, Value), Value \== false), V).
feature(obstructed, P, V) :- !, flag(blocked(P), V).
feature(obstructs, P, V) :- !, flag(obstructed_by(_, P), V).
feature(neighbourCount, P, V) :- !, neighbour_count(P, V).
feature(contactCount, P, V) :- !, aggregate_all(count, Q, in_contact(P, Q), V).
feature(freeGraspRatio, P, V) :- !,
    (   kb_fact(freeGraspRatio, P, Level), level_value(Level, V) -> true ; V = 0 ).
feature(graspFailed, P, V) :- !, failures(P, V).

level_value(low, 0).
level_value(mid, 1).
level_value(high, 2).

% ---------------------------------------------------------------------------------------------
% Knowledge written back to the knowledge base
% ---------------------------------------------------------------------------------------------

derived(isA, Object, Class) :- known_object(Object), most_specific_class(Object, Class).
derived(isEmpty, B, true) :- is_empty(B).
derived(isFull, B, true) :- is_full(B).
derived(isTargetBin, B, true) :- is_target_bin(B).
derived(isGoalBin, B, true) :- is_goal_bin(B).
derived(taskDone, B, true) :- task_done, is_target_bin(B).
derived(blocked, P, true) :- blocked(P).
derived(free, P, true) :- free(P).
derived(crowded, P, true) :- crowded(P).
derived(isolated, P, true) :- isolated(P).
derived(avoid, P, true) :- avoid(P).
derived(graspable, P, true) :- graspable(P).
derived(pickCandidate, P, true) :- pick_candidate(P).

derived2(inContact, P, Q, true) :- in_contact(P, Q).
derived2(unstackFirst, P, Q, true) :- unstack_first(P, Q).
