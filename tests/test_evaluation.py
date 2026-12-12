"""Tests de la evaluación de rutas y la política de recarga."""

import math
from itertools import pairwise
from pathlib import Path

from drone_routing.evaluation import evaluate
from drone_routing.instance import Instance, SensitiveZone, load_instance
from drone_routing.network import build_network

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def line_instance(capacity: float, stations=None, sensitive=None) -> Instance:
    """Hub en (0, 0) y destinos en (5, 0) y (10, 0), sin obstáculos."""
    return Instance(
        name="line",
        hub=(0.0, 0.0),
        destinations=[(5.0, 0.0), (10.0, 0.0)],
        stations=stations or [],
        no_fly=[],
        sensitive=sensitive or [],
        wind=(0.0, 0.0),
        battery_capacity=capacity,
        consumption_per_km=1.0,
    )


def test_route_without_recharges():
    inst = line_instance(capacity=100.0)
    sol = evaluate([1, 2], build_network(inst), inst)
    assert sol.feasible
    assert sol.stops == (0, 1, 2, 0)
    assert math.isclose(sol.distance, 20.0)  # 5 + 5 + 10
    assert sol.recharges == 0


def test_route_with_one_recharge():
    # 20 km de ruta con 12 de batería: tiene que recargar en (10, 1).
    inst = line_instance(capacity=12.0, stations=[(10.0, 1.0)])
    sol = evaluate([1, 2], build_network(inst), inst)
    assert sol.feasible
    assert sol.recharges == 1
    assert 3 in sol.stops  # la estación es el punto 3
    assert sol.distance > 20.0  # el desvío alarga la ruta


def test_route_is_infeasible_without_stations():
    inst = line_instance(capacity=12.0)
    sol = evaluate([1, 2], build_network(inst), inst)
    assert not sol.feasible
    assert math.isinf(sol.distance)


def test_risk_is_accumulated():
    zone = SensitiveZone(center=(7.5, 0.0), radius=1.0, risk=2.0)
    inst = line_instance(capacity=100.0, sensitive=[zone])
    sol = evaluate([1, 2], build_network(inst), inst)
    assert math.isclose(sol.risk, 8.0)  # se cruza la zona dos veces: 2 × 2 km × 2


def test_example_route_distance_matches_legs():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    sol = evaluate([1, 2, 3, 4, 5, 6], net, inst)
    assert sol.feasible
    legs = sum(net.dist[u][v] for u, v in pairwise(sol.stops))
    assert math.isclose(sol.distance, legs, abs_tol=1e-6)
    assert sol.stops[0] == 0 and sol.stops[-1] == 0
    assert sorted(set(sol.stops) - {0, 7}) == [1, 2, 3, 4, 5, 6]
