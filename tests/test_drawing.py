"""Test del dibujo de mapas."""

from pathlib import Path

from drone_routing.drawing import plot_hub_paths, plot_route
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
