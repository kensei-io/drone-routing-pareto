"""Construcción de rutas a partir de la geometría del mapa.

Dos ideas clásicas para el viajante en el plano:

- Barrido angular: se ordenan los destinos por el ángulo que forman con el
  hub y se visitan en ese orden, como si un radar girara alrededor del hub.
- Inserción sobre la envolvente convexa: en un circuito óptimo los puntos de
  la envolvente aparecen en su orden cíclico, así que se parte de ella y se
  insertan los puntos interiores donde menos aumenten el coste.

El coste de cada tramo es una suma ponderada de distancia, riesgo y energía
(la energía sustituye a las recargas, que no se pueden sumar tramo a tramo).
Cada vector de pesos da una ruta distinta y así se cubren varias zonas del
frente.
"""

import itertools
import math
from collections.abc import Sequence

from drone_routing.geometry import convex_hull
from drone_routing.instance import Instance
from drone_routing.network import Network

Matrix = list[list[float]]


def weighted_cost(network: Network, weights: Sequence[float]) -> Matrix:
    """Matriz de coste por tramo: w·(distancia, riesgo, energía) normalizados.

    Cada criterio se divide por su valor medio para que los pesos sean
    comparables aunque las unidades no lo sean.
    """
    k = network.size
    matrices = (network.dist, network.risk, network.energy)
    scales = []
    for m in matrices:
        values = [m[i][j] for i in range(k) for j in range(k) if i != j]
        mean = sum(values) / len(values) if values else 0.0
        scales.append(mean if mean > 0 else 1.0)
    return [
        [
            sum(
                w * m[i][j] / s
                for w, m, s in zip(weights, matrices, scales, strict=True)
            )
            for j in range(k)
        ]
        for i in range(k)
    ]


def route_cost(order: Sequence[int], cost: Matrix) -> float:
    """Coste de hub -> order -> hub con la matriz dada."""
    seq = [0, *order, 0]
    return sum(cost[a][b] for a, b in itertools.pairwise(seq))


def sweep_orders(instance: Instance) -> list[list[int]]:
    """Rutas de barrido angular, empezando por cada destino y en ambos sentidos."""
    hx, hy = instance.hub
    destinations = range(1, instance.n_destinations + 1)
    by_angle = sorted(
        destinations,
        key=lambda j: math.atan2(
            instance.points[j][1] - hy, instance.points[j][0] - hx
        ),
    )
    orders = []
    for start in range(len(by_angle)):
        ccw = by_angle[start:] + by_angle[:start]
        orders.extend([ccw, ccw[::-1]])
    return orders


def _cheapest_insertion(cycle: list[int], node: int, cost: Matrix) -> tuple[float, int]:
    """Mejor posición para meter node en el ciclo: (aumento de coste, índice)."""
    best = (math.inf, 0)
    for pos in range(len(cycle)):
        a, b = cycle[pos], cycle[(pos + 1) % len(cycle)]
        delta = cost[a][node] + cost[node][b] - cost[a][b]
        if delta < best[0]:
            best = (delta, pos + 1)
    return best


def hull_insertion_order(instance: Instance, cost: Matrix) -> list[int]:
    """Ruta por inserción a partir de la envolvente convexa de hub y destinos.

    Se parte del ciclo de la envolvente (con el hub dentro aunque no esté en
    ella) y en cada paso se inserta el punto interior cuya mejor inserción
    cuesta menos.
    """
    points = instance.points[: instance.n_destinations + 1]  # hub y destinos
    cycle = convex_hull(points)
    if 0 not in cycle:
        cycle.insert(_cheapest_insertion(cycle, 0, cost)[1], 0)

    remaining = [j for j in range(1, len(points)) if j not in cycle]
    while remaining:
        _delta, pos, node = min(
            (*_cheapest_insertion(cycle, j, cost), j) for j in remaining
        )
        cycle.insert(pos, node)
        remaining.remove(node)

    start = cycle.index(0)
    return cycle[start + 1 :] + cycle[:start]
