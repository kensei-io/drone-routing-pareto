"""Tests de la red de caminos entre puntos clave."""

import itertools
import math
from pathlib import Path

import pytest

from drone_routing.geometry import distance, point_in_polygon, segment_crosses_polygon
from drone_routing.instance import Instance, SensitiveZone, load_instance
from drone_routing.network import build_network, corner_waypoints

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"
WALL = [(4.0, -1.0), (6.0, -1.0), (6.0, 3.0), (4.0, 3.0)]


def make_instance(**changes) -> Instance:
    """Mapa mínimo: hub en (0, 0) y un destino en (10, 0)."""
    base = {
        "name": "test",
        "hub": (0.0, 0.0),
        "destinations": [(10.0, 0.0)],
        "stations": [],
        "no_fly": [],
        "sensitive": [],
        "wind": (0.0, 0.0),
        "battery_capacity": 100.0,
        "consumption_per_km": 1.0,
    }
    base.update(changes)
    return Instance(**base)


def test_direct_path_without_obstacles():
    net = build_network(make_instance())
    assert net.paths[0][1] == [(0.0, 0.0), (10.0, 0.0)]
    assert math.isclose(net.dist[0][1], 10.0)
    assert math.isclose(net.energy[0][1], 10.0)  # sin viento: 1 por km


def test_path_goes_around_a_wall():
    net = build_network(make_instance(no_fly=[WALL]))
    path = net.paths[0][1]
    assert len(path) > 2  # ya no es una línea recta
    assert net.dist[0][1] > 10.0
    for a, b in itertools.pairwise(path):
        assert not segment_crosses_polygon(a, b, WALL)


def test_wind_makes_energy_directional():
    net = build_network(make_instance(wind=(0.2, 0.0)))
    assert math.isclose(net.energy[0][1], 8.0)  # a favor del viento
    assert math.isclose(net.energy[1][0], 12.0)  # en contra
    assert net.dist[0][1] == net.dist[1][0]  # la distancia no cambia


def test_risk_inside_sensitive_zone():
    zone = SensitiveZone(center=(5.0, 0.0), radius=1.0, risk=3.0)
    net = build_network(make_instance(sensitive=[zone]))
    assert math.isclose(net.risk[0][1], 6.0)  # 2 km dentro × 3 por km


def test_point_inside_no_fly_is_rejected():
    with pytest.raises(ValueError):
        build_network(make_instance(destinations=[(5.0, 1.0)], no_fly=[WALL]))


def test_corner_waypoints_are_outside():
    waypoints = corner_waypoints(WALL)
    assert len(waypoints) == 4  # un rectángulo tiene 4 esquinas convexas
    for w in waypoints:
        assert not point_in_polygon(w, WALL)


def test_example_network_is_consistent():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    k = net.size
    for i in range(k):
        for j in range(k):
            if i == j:
                continue
            path = net.paths[i][j]
            assert path[0] == inst.points[i] and path[-1] == inst.points[j]
            for a, b in itertools.pairwise(path):
                assert not any(segment_crosses_polygon(a, b, p) for p in inst.no_fly)
            assert net.dist[i][j] >= distance(inst.points[i], inst.points[j]) - 1e-9
            # Camino más corto: nunca mejora pasando por un tercer punto.
            for m in range(k):
                assert net.dist[i][j] <= net.dist[i][m] + net.dist[m][j] + 1e-9
