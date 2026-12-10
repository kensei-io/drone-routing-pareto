"""Tests del recocido simulado multiobjetivo."""

import random
from pathlib import Path

import pytest

from drone_routing import exact_bb, metaheuristic
from drone_routing.instance import load_instance
from drone_routing.metaheuristic.moves import MOVES, random_neighbor
from drone_routing.metaheuristic.solver import ARCHIVE_SIZE, _trim
from drone_routing.network import build_network
from drone_routing.pareto import ParetoArchive

EXAMPLE = Path(__file__).parent.parent / "data" / "instances" / "example.json"


@pytest.mark.parametrize("move", MOVES)
def test_moves_keep_a_permutation(move):
    rng = random.Random(0)
    order = list(range(1, 11))
    for _ in range(50):
        new = move(order, rng)
        assert sorted(new) == order
    assert random_neighbor([1], rng) == [1]


def test_same_seed_same_front():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    a = metaheuristic.solve(net, inst, seed=3, evaluations=3000)
    b = metaheuristic.solve(net, inst, seed=3, evaluations=3000)
    assert [s.objectives for s in a.front] == [s.objectives for s in b.front]


def test_finds_exact_front_on_example():
    inst = load_instance(EXAMPLE)
    net = build_network(inst)
    exact = sorted(s.objectives for s in exact_bb.solve(net, inst).front)
    result = metaheuristic.solve(net, inst, seed=1)
    found = [s.objectives for s in result.front]
    assert sorted(found) == exact


def test_trim_keeps_extremes():
    archive = ParetoArchive()
    for i in range(ARCHIVE_SIZE + 20):
        archive.add((i, ARCHIVE_SIZE + 20 - i, 0), None)
    _trim(archive, ARCHIVE_SIZE)
    objectives = archive.objectives()
    assert len(objectives) == ARCHIVE_SIZE
    assert (0, ARCHIVE_SIZE + 20, 0) in objectives
    assert (ARCHIVE_SIZE + 19, 1, 0) in objectives
