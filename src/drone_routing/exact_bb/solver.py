"""Ramificación y poda para el frente de Pareto exacto.

Se construyen las rutas destino a destino en profundidad. En cada nodo del
árbol se suma lo ya recorrido y una cota inferior de lo que falta; si alguna
solución del archivo domina (o iguala) a ese vector, ninguna ruta de esa rama
puede entrar en el frente y se poda. Los hijos se exploran del destino más
cercano al más lejano para encontrar pronto rutas buenas y podar más.
"""

import time
from dataclasses import dataclass

from drone_routing.evaluation import RouteState, Solution, advance, start_state
from drone_routing.exact_bb.bounds import lower_bound
from drone_routing.instance import Instance
from drone_routing.network import Network
from drone_routing.pareto import ParetoArchive

DEFAULT_TIME_LIMIT = 120.0  # segundos


@dataclass
class BBResult:
    """Resultado de la búsqueda."""

    front: list[Solution]
    complete: bool  # False si se agotó el tiempo antes de recorrer el árbol
    nodes: int  # nodos del árbol visitados
    pruned: int  # ramas descartadas por la cota
    elapsed: float  # segundos


class _TimeUp(Exception):
    pass


def solve(
    network: Network, instance: Instance, time_limit: float = DEFAULT_TIME_LIMIT
) -> BBResult:
    """Calcula el frente de Pareto exacto (o el mejor hallado si hay límite)."""
    archive = ParetoArchive()
    counters = {"nodes": 0, "pruned": 0}
    start = time.perf_counter()
    deadline = start + time_limit

    def branch(state: RouteState, order: list[int], pending: list[int]) -> None:
        counters["nodes"] += 1
        if time.perf_counter() > deadline:
            raise _TimeUp

        if not pending:
            final = advance(state, 0, network, instance)
            if final is not None:
                solution = Solution(
                    tuple(order), final.stops, final.objectives, feasible=True
                )
                archive.add(final.objectives, solution)
            return

        for v in sorted(pending, key=lambda j: network.dist[state.node][j]):
            child = advance(state, v, network, instance)
            if child is None:
                continue
            rest = [j for j in pending if j != v]
            bound = lower_bound(v, rest, child.battery, network, instance)
            estimate = tuple(
                a + b for a, b in zip(child.objectives, bound, strict=True)
            )
            if archive.dominated_by_archive(estimate):
                counters["pruned"] += 1
                continue
            branch(child, [*order, v], rest)

    destinations = list(range(1, instance.n_destinations + 1))
    complete = True
    try:
        branch(start_state(instance), [], destinations)
    except _TimeUp:
        complete = False

    front = sorted(archive.solutions(), key=lambda s: s.objectives)
    return BBResult(
        front=front,
        complete=complete,
        nodes=counters["nodes"],
        pruned=counters["pruned"],
        elapsed=time.perf_counter() - start,
    )
