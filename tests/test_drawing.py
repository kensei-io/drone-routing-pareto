"""Test del dibujo de mapas."""

from pathlib import Path

from drone_routing.drawing import (
    compromise,
    plot_compromise,
    plot_hub_paths,
    plot_route,
)
from drone_routing.evaluation import Solution
from drone_routing.instance import load_instance
from drone_routing.network import build_network

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def test_plot_hub_paths_creates_image(tmp_path):
    inst = load_instance(EXAMPLE)
    out = plot_hub_paths(inst, build_network(inst), tmp_path / "map.png")
    assert out.exists() and out.stat().st_size > 0


def test_plot_route_creates_image(tmp_path):
    inst = load_instance(EXAMPLE)
    out = plot_route(inst, build_network(inst), [1, 2, 3, 4, 5, 6], tmp_path / "r.png")
    assert out.exists() and out.stat().st_size > 0


def test_compromise_is_closest_to_ideal():
    def sol(d, r, k):
        return Solution(order=(), stops=(), objectives=(d, r, k), feasible=True)

    # Los extremos son malos en un objetivo; el del medio es el equilibrado.
    front = [sol(10, 9, 1), sol(12, 4, 1), sol(18, 1, 1)]
    assert compromise(front).objectives == (12, 4, 1)


def test_plot_compromise_creates_image(tmp_path):
    inst = load_instance(EXAMPLE)
    out = plot_compromise(inst, build_network(inst), tmp_path / "c.png")
    assert out.exists() and out.stat().st_size > 0
