"""Tests de la carga y el guardado de instancias."""

from pathlib import Path

from drone_routing.instance import load_instance, save_instance

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


def test_load_example():
    inst = load_instance(EXAMPLE)
    assert inst.n_destinations == 6
    assert len(inst.stations) == 1
    assert len(inst.no_fly) == 3
    assert inst.points[0] == inst.hub
    assert list(inst.station_ids()) == [7]


def test_save_and_load_roundtrip(tmp_path):
    inst = load_instance(EXAMPLE)
    save_instance(inst, tmp_path / "copy.json")
    assert load_instance(tmp_path / "copy.json") == inst
