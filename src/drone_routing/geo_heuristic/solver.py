"""Heurística geométrica: construcción, mejora 2-opt y escalarización.

Para cada vector de pesos se construyen rutas por inserción sobre la
envolvente convexa y por barrido angular, se mejoran con 2-opt sobre el coste
ponderado y se evalúan con la política de recarga real. Todas las rutas
evaluadas pasan por un archivo de Pareto, que se queda con las no dominadas.
El método es determinista.
"""

import itertools
import time
from dataclasses import dataclass

from drone_routing.evaluation import Solution, evaluate
from drone_routing.geo_heuristic.construction import (
    hull_insertion_order,
    route_cost,
    sweep_orders,
    weighted_cost,
)
from drone_routing.geo_heuristic.improve import two_opt
from drone_routing.instance import Instance
from drone_routing.network import Network
from drone_routing.pareto import ParetoArchive


@dataclass
class GeoResult:
    """Resultado de la heurística."""

    front: list[Solution]
    evaluated: int  # rutas evaluadas
    elapsed: float  # segundos


def weight_grid(steps: int = 4) -> list[tuple[float, float, float]]:
    """Pesos (distancia, riesgo, energía) que suman 1, en pasos de 1/steps."""
    return [
        (a / steps, b / steps, (steps - a - b) / steps)
        for a, b in itertools.product(range(steps + 1), repeat=2)
        if a + b <= steps
    ]


def solve(network: Network, instance: Instance, steps: int = 4) -> GeoResult:
    """Aproxima el frente de Pareto con la heurística geométrica."""
    start = time.perf_counter()
    archive = ParetoArchive()
    evaluated = 0

    def consider(order: list[int]) -> None:
        nonlocal evaluated
        evaluated += 1
        sol = evaluate(order, network, instance)
        if sol.feasible:
            archive.add(sol.objectives, sol)

    sweeps = sweep_orders(instance)
    for order in sweeps:
        consider(order)

    for weights in weight_grid(steps):
        cost = weighted_cost(network, weights)
        hull = hull_insertion_order(instance, cost)
        best_sweep = min(sweeps, key=lambda o: route_cost(o, cost))
        for order in (hull, hull[::-1], best_sweep):
            consider(two_opt(order, cost))

    front = sorted(archive.solutions(), key=lambda s: s.objectives)
    return GeoResult(
        front=front, evaluated=evaluated, elapsed=time.perf_counter() - start
    )
