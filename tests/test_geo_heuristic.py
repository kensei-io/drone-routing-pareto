"""Tests de la heurística geométrica."""

import math
from pathlib import Path

from drone_routing import exact_bb, geo_heuristic
from drone_routing.geo_heuristic.construction import (
    hull_insertion_order,
    route_cost,
    sweep_orders,
    weighted_cost,
)
from drone_routing.geo_heuristic.improve import two_opt
from drone_routing.geo_heuristic.solver import weight_grid
from drone_routing.instance import Instance, load_instance
from drone_routing.network import build_network
from drone_routing.pareto import dominates

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def circle_instance(n: int = 8) -> Instance:
    """Hub en el centro y n destinos repartidos en una circunferencia."""
    angles = [2 * math.pi * k / n for k in range(n)]
    return Instance(
        name="circle",
        hub=(0.0, 0.0),
        destinations=[(5 * math.cos(a), 5 * math.sin(a)) for a in angles],
        stations=[],
        no_fly=[],
        sensitive=[],
        wind=(0.0, 0.0),
        battery_capacity=1000.0,
        consumption_per_km=1.0,
    )


def is_rotation_of(order, cycle):
    doubled = cycle + cycle
    return any(doubled[i : i + len(order)] == order for i in range(len(cycle)))


def test_sweep_orders_are_permutations():
    inst = load_instance(EXAMPLE)
    orders = sweep_orders(inst)
    assert len(orders) == 2 * inst.n_destinations
    assert all(sorted(o) == list(range(1, inst.n_destinations + 1)) for o in orders)


def test_hull_insertion_follows_the_circle():
    # Todos los destinos están en la envolvente: la ruta debe recorrerla en orden.
    inst = circle_instance()
    order = hull_insertion_order(inst, weighted_cost(build_network(inst), (1, 0, 0)))
    ring = list(range(1, 9))
    assert is_rotation_of(order, ring) or is_rotation_of(order, ring[::-1])


def test_two_opt_never_worsens():
    inst = load_instance(EXAMPLE)
    cost = weighted_cost(build_network(inst), (1, 0, 0))
    start = [1, 4, 2, 5, 3, 6]  # orden con cruces
    improved = two_opt(start, cost)
    assert sorted(improved) == sorted(start)
    assert route_cost(improved, cost) < route_cost(start, cost)


def test_weight_grid_sums_to_one():
    grid = weight_grid(4)
    assert len(grid) == 15
    assert all(math.isclose(sum(w), 1.0) for w in grid)


def test_heuristic_front_is_not_better_than_exact():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    exact = [s.objectives for s in exact_bb.solve(net, inst).front]
    result = geo_heuristic.solve(net, inst)
    assert result.front and all(s.feasible for s in result.front)
    for sol in result.front:
        # Cada ruta de la heurística está en el frente exacto o dominada por él.
        assert sol.objectives in exact or any(
            dominates(e, sol.objectives) for e in exact
        )
