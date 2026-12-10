"""Tests de las primitivas geométricas."""

import math

import pytest

from drone_routing.geometry import (
    convex_hull,
    orientation,
    point_in_polygon,
    segment_crosses_polygon,
    segment_length_in_circle,
    segments_intersect,
)

SQUARE = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]


def test_orientation():
    assert orientation((0, 0), (1, 0), (1, 1)) == 1  # giro a la izquierda
    assert orientation((0, 0), (1, 0), (1, -1)) == -1  # giro a la derecha
    assert orientation((0, 0), (1, 1), (2, 2)) == 0  # alineados


@pytest.mark.parametrize(
    ("p1", "p2", "q1", "q2", "expected"),
    [
        ((0, 0), (2, 2), (0, 2), (2, 0), True),  # se cruzan en X
        ((0, 0), (1, 0), (0, 1), (1, 1), False),  # paralelos separados
        ((0, 0), (2, 0), (1, 0), (3, 0), True),  # alineados y solapados
        ((0, 0), (1, 0), (2, 0), (3, 0), False),  # alineados sin tocarse
        ((0, 0), (2, 0), (1, 0), (1, 5), True),  # uno toca al otro en un extremo
    ],
)
def test_segments_intersect(p1, p2, q1, q2, expected):
    assert segments_intersect(p1, p2, q1, q2) is expected


def test_point_in_polygon():
    assert point_in_polygon((2, 2), SQUARE)
    assert not point_in_polygon((5, 2), SQUARE)
    assert not point_in_polygon((4, 2), SQUARE)  # el borde cuenta como fuera


@pytest.mark.parametrize(
    ("a", "b", "expected"),
    [
        ((-1, 2), (5, 2), True),  # atraviesa el cuadrado
        ((-1, 5), (5, 5), False),  # pasa por encima
        ((0, -1), (0, 5), False),  # recorre un lado: permitido
        ((-1, -1), (5, 5), True),  # diagonal de vértice a vértice: atraviesa
        ((-2, 2), (0, 4), False),  # toca solo un vértice
        ((1, 1), (2, 2), True),  # completamente dentro
    ],
)
def test_segment_crosses_polygon(a, b, expected):
    assert segment_crosses_polygon(a, b, SQUARE) is expected


def test_segment_length_in_circle():
    # Atraviesa por el centro un círculo de radio 1: recorre el diámetro.
    assert math.isclose(segment_length_in_circle((-3, 0), (3, 0), (0, 0), 1), 2.0)
    # Empieza dentro del círculo: solo cuenta desde el centro hasta el borde.
    assert math.isclose(segment_length_in_circle((0, 0), (3, 0), (0, 0), 1), 1.0)
    # Pasa lejos: no recorre nada dentro.
    assert segment_length_in_circle((-3, 5), (3, 5), (0, 0), 1) == 0.0


def test_convex_hull():
    # Cuadrado con un punto dentro y otro en mitad de un lado.
    pts = [(0, 0), (2, 0), (2, 2), (0, 2), (1, 1), (1, 0)]
    hull = convex_hull(pts)
    assert sorted(hull) == [0, 1, 2, 3]
    # Sentido antihorario: el área con signo es positiva.
    ring = [pts[i] for i in hull]
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, ring[1:] + ring[:1]))
    assert area > 0
