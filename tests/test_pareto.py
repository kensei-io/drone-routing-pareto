"""Tests de las herramientas multiobjetivo."""

import math

from drone_routing.pareto import (
    ParetoArchive,
    crowding_distance,
    diversity,
    dominates,
    fast_nondominated_sort,
    hypervolume,
    normalize,
)


def test_dominates():
    assert dominates((1, 2), (2, 2))  # mejor en uno, igual en otro
    assert not dominates((1, 3), (2, 2))  # mejor en uno, peor en otro
    assert not dominates((2, 2), (2, 2))  # iguales: ninguno domina


def test_archive_keeps_only_nondominated():
    archive = ParetoArchive()
    assert archive.add((3, 3), "a")
    assert archive.add((1, 4), "b")
    assert not archive.add((4, 4), "c")  # dominado por (3, 3)
    assert archive.add((2, 2), "d")  # domina a (3, 3), que sale
    assert not archive.add((2, 2), "e")  # repetido
    assert sorted(archive.objectives()) == [(1, 4), (2, 2)]
    assert archive.dominated_by_archive((5, 5))
    assert not archive.dominated_by_archive((0, 9))


def test_fast_nondominated_sort():
    points = [(1, 4), (2, 2), (3, 3), (4, 1), (5, 5)]
    assert fast_nondominated_sort(points) == [[0, 1, 3], [2], [4]]


def test_crowding_distance_extremes_are_infinite():
    cd = crowding_distance([(1, 4), (2, 2), (4, 1)])
    assert math.isinf(cd[0]) and math.isinf(cd[2])
    assert math.isclose(cd[1], 3 / 3 + 3 / 3)  # (4 − 1)/3 en cada objetivo


def test_hypervolume_2d():
    # Escalera de tres puntos con referencia (4, 4): 1 + 2 + 3 = 6.
    assert math.isclose(hypervolume([(1, 3), (2, 2), (3, 1)], (4, 4)), 6.0)
    assert hypervolume([(5, 5)], (4, 4)) == 0.0  # fuera de la referencia


def test_hypervolume_3d():
    assert math.isclose(hypervolume([(1, 1, 1)], (2, 2, 2)), 1.0)
    # Dos cajas que se solapan: 1·2·2 + 2·1·2 − 1·1·2 = 6.
    assert math.isclose(hypervolume([(1, 0, 0), (0, 1, 0)], (2, 2, 2)), 6.0)


def test_normalize_and_diversity():
    pts = normalize([(10, 0), (20, 5)], ideal=(10, 0), nadir=(20, 5))
    assert pts == [(0.0, 0.0), (1.0, 1.0)]
    assert math.isclose(diversity(pts), math.sqrt(2))
    assert diversity([(1, 1)]) == 0.0
