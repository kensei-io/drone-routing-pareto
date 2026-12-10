"""Mejora local 2-opt de una ruta con un coste por tramo.

Un movimiento 2-opt quita dos tramos de la ruta y vuelve a unir las dos
partes invirtiendo el trozo central. En el plano, cuando dos tramos se
cruzan, deshacer el cruce de esta forma acorta la ruta. Aquí se acepta
cualquier inversión que reduzca el coste ponderado. Como la energía depende
del viento, el coste no es simétrico y se recalcula la ruta entera.
"""

from drone_routing.geo_heuristic.construction import Matrix, route_cost

EPS = 1e-9


def two_opt(order: list[int], cost: Matrix, max_passes: int = 50) -> list[int]:
    """Aplica 2-opt (primera mejora) hasta que ningún movimiento mejora."""
    best = list(order)
    best_cost = route_cost(best, cost)
    n = len(best)
    for _ in range(max_passes):
        improved = False
        for i in range(n - 1):
            for j in range(i + 1, n):
                candidate = best[:i] + best[i : j + 1][::-1] + best[j + 1 :]
                c = route_cost(candidate, cost)
                if c < best_cost - EPS:
                    best, best_cost = candidate, c
                    improved = True
        if not improved:
            break
    return best
