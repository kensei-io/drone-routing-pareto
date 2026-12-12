"""Tests del generador de instancias."""

from drone_routing import geo_heuristic
from drone_routing.generator import generate_instance
from drone_routing.geometry import point_in_polygon
from drone_routing.network import build_network


def test_same_seed_same_instance():
    assert generate_instance(10, 7) == generate_instance(10, 7)
    assert generate_instance(10, 7) != generate_instance(10, 8)


def test_instance_is_valid_and_needs_recharges():
    inst = generate_instance(12, 3)
    assert inst.n_destinations == 12
    assert len(inst.no_fly) >= 3
    for p in inst.points:
        assert not any(point_in_polygon(p, poly) for poly in inst.no_fly)
    front = geo_heuristic.solve(build_network(inst), inst).front
    assert front  # hay al menos una ruta factible
    assert all(s.recharges >= 1 for s in front)
