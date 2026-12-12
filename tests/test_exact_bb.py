"""Tests de la ramificación y poda.

En instancias pequeñas se puede probar todas las permutaciones, así que el
frente de la ramificación y poda tiene que coincidir con el de fuerza bruta.
"""

import dataclasses
import itertools
from pathlib import Path

import pytest

from drone_routing.evaluation import advance, evaluate, start_state
from drone_routing.exact_bb import solve
from drone_routing.exact_bb.bounds import lower_bound
from drone_routing.instance import load_instance
from drone_routing.network import build_network
from drone_routing.pareto import ParetoArchive

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def brute_force_front(network, instance):
    archive = ParetoArchive()
    for order in itertools.permutations(range(1, instance.n_destinations + 1)):
        sol = evaluate(order, network, instance)
        if sol.feasible:
            archive.add(sol.objectives, sol)
    return sorted(archive.objectives())


@pytest.mark.parametrize("capacity", [25.0, 15.0])
def test_front_matches_brute_force(capacity):
    # Con 15 de batería hacen falta dos recargas.
    inst = dataclasses.replace(load_instance(EXAMPLE), battery_capacity=capacity)
    net = build_network(inst)
    result = solve(net, inst)
    assert result.complete
    assert sorted(s.objectives for s in result.front) == brute_force_front(net, inst)


def test_no_feasible_route_gives_empty_front():
    inst = dataclasses.replace(load_instance(EXAMPLE), battery_capacity=10.0)
    result = solve(build_network(inst), inst)
    assert result.complete and result.front == []


def test_bound_never_exceeds_real_cost():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    for order in itertools.permutations(range(1, inst.n_destinations + 1)):
        total = evaluate(order, net, inst).objectives
        state = start_state(inst)
        for k, v in enumerate(order):
            state = advance(state, v, net, inst)
            bound = lower_bound(v, list(order[k + 1 :]), state.battery, net, inst)
            rest = [t - s for t, s in zip(total, state.objectives, strict=True)]
            # 1e-6: el coste total está redondeado a 6 decimales
            assert all(b <= r + 1e-6 for b, r in zip(bound, rest, strict=True))


def test_time_limit_stops_search():
    inst = load_instance(EXAMPLE)
    result = solve(build_network(inst), inst, time_limit=0.0)
    assert not result.complete
