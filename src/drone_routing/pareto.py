"""Herramientas multiobjetivo (todos los objetivos se minimizan).

Dominancia, archivo de soluciones no dominadas, ordenación no dominada y
distancia de crowding de NSGA-II, hipervolumen y diversidad de un frente.
"""

import itertools
import math
from collections.abc import Sequence

Vector = Sequence[float]


def dominates(a: Vector, b: Vector) -> bool:
    """a domina a b si no es peor en ningún objetivo y es mejor en alguno."""
    return all(x <= y for x, y in zip(a, b, strict=True)) and any(
        x < y for x, y in zip(a, b, strict=True)
    )


class ParetoArchive:
    """Conjunto de soluciones no dominadas encontradas hasta el momento.

    Cada entrada es (objetivos, solución). Si llegan dos soluciones con los
    mismos objetivos, se conserva solo la primera.
    """

    def __init__(self) -> None:
        self.entries: list[tuple[tuple[float, ...], object]] = []

    def add(self, objectives: Vector, solution: object) -> bool:
        """Intenta añadir una solución; devuelve True si entra en el archivo."""
        obj = tuple(objectives)
        for other, _ in self.entries:
            if other == obj or dominates(other, obj):
                return False
        self.entries = [(o, s) for o, s in self.entries if not dominates(obj, o)]
        self.entries.append((obj, solution))
        return True

    def dominated_by_archive(self, objectives: Vector) -> bool:
        """Indica si algún elemento del archivo domina o iguala a objectives."""
        obj = tuple(objectives)
        return any(o == obj or dominates(o, obj) for o, _ in self.entries)

    def objectives(self) -> list[tuple[float, ...]]:
        return [o for o, _ in self.entries]

    def solutions(self) -> list[object]:
        return [s for _, s in self.entries]

    def __len__(self) -> int:
        return len(self.entries)


def fast_nondominated_sort(points: Sequence[Vector]) -> list[list[int]]:
    """Ordenación no dominada de NSGA-II: lista de frentes con los índices.

    El frente 0 son los puntos no dominados; el frente 1, los que solo están
    dominados por los del frente 0; y así sucesivamente.
    """
    n = len(points)
    dominated_by = [[] for _ in range(n)]  # a quién domina cada punto
    count = [0] * n  # cuántos puntos dominan a cada uno
    for i, j in itertools.combinations(range(n), 2):
        if dominates(points[i], points[j]):
            dominated_by[i].append(j)
            count[j] += 1
        elif dominates(points[j], points[i]):
            dominated_by[j].append(i)
            count[i] += 1
    fronts = [[i for i in range(n) if count[i] == 0]]
    while fronts[-1]:
        nxt = []
        for i in fronts[-1]:
            for j in dominated_by[i]:
                count[j] -= 1
                if count[j] == 0:
                    nxt.append(j)
        fronts.append(nxt)
    return fronts[:-1]


def crowding_distance(points: Sequence[Vector]) -> list[float]:
    """Distancia de crowding de NSGA-II para los puntos de un mismo frente.

    Mide lo aislado que está cada punto respecto a sus vecinos; los extremos
    de cada objetivo reciben infinito para conservarlos siempre.
    """
    n = len(points)
    if n <= 2:
        return [math.inf] * n
    distance = [0.0] * n
    for m in range(len(points[0])):
        order = sorted(range(n), key=lambda i: points[i][m])
        low, high = points[order[0]][m], points[order[-1]][m]
        distance[order[0]] = distance[order[-1]] = math.inf
        if high == low:
            continue
        for k in range(1, n - 1):
            gap = points[order[k + 1]][m] - points[order[k - 1]][m]
            distance[order[k]] += gap / (high - low)
    return distance


def normalize(
    points: Sequence[Vector], ideal: Vector, nadir: Vector
) -> list[tuple[float, ...]]:
    """Lleva cada objetivo a [0, 1] usando el punto ideal y el nadir."""
    return [
        tuple(
            (x - lo) / (hi - lo) if hi > lo else 0.0
            for x, lo, hi in zip(p, ideal, nadir, strict=True)
        )
        for p in points
    ]


def _hypervolume_2d(
    points: list[tuple[float, float]], ref: tuple[float, float]
) -> float:
    """Área dominada en 2D: se recorren los puntos de izquierda a derecha."""
    pts = sorted(p for p in points if p[0] < ref[0] and p[1] < ref[1])
    area, best_y = 0.0, ref[1]
    for i, (x, y) in enumerate(pts):
        if y >= best_y:
            continue  # dominado por un punto anterior
        next_x = ref[0]
        for x2, y2 in pts[i + 1 :]:
            if y2 < y:
                next_x = x2
                break
        area += (next_x - x) * (ref[1] - y)
        best_y = y
    return area


def hypervolume(points: Sequence[Vector], ref: Vector) -> float:
    """Volumen del espacio dominado por los puntos y limitado por ref.

    En 3D se corta el espacio en rebanadas según el tercer objetivo: cada
    rebanada es el área 2D dominada por los puntos que ya están por debajo,
    multiplicada por su grosor.
    """
    pts = [tuple(p) for p in points if all(x < r for x, r in zip(p, ref, strict=True))]
    if not pts:
        return 0.0
    if len(ref) == 2:
        return _hypervolume_2d(pts, (ref[0], ref[1]))
    if len(ref) != 3:
        raise ValueError("Solo se admiten 2 o 3 objetivos")
    levels = sorted({p[2] for p in pts}) + [ref[2]]
    volume = 0.0
    for z, z_next in itertools.pairwise(levels):
        slice_pts = [(p[0], p[1]) for p in pts if p[2] <= z]
        volume += _hypervolume_2d(slice_pts, (ref[0], ref[1])) * (z_next - z)
    return volume


def diversity(points: Sequence[Vector]) -> float:
    """Distancia media entre cada par de soluciones del frente."""
    if len(points) < 2:
        return 0.0
    pairs = list(itertools.combinations(points, 2))
    return sum(math.dist(a, b) for a, b in pairs) / len(pairs)
