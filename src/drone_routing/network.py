"""Red de caminos entre los puntos del mapa.

Para cada par de puntos clave (hub, destinos y estaciones) se calcula el camino
más corto que no atraviesa ninguna zona prohibida, usando un grafo de
visibilidad, y sobre ese camino se obtienen los tres costes del tramo:
distancia, riesgo y energía de batería.
"""

import heapq
import itertools
import math
from dataclasses import dataclass

from drone_routing.geometry import (
    Point,
    Polygon,
    distance,
    point_in_polygon,
    segment_crosses_polygon,
    segment_length_in_circle,
)
from drone_routing.instance import Instance

# Separación (km) entre las esquinas de una zona prohibida y el punto por el
# que pasa el dron al rodearla, para no rozar el borde.
CORNER_MARGIN = 0.05


def signed_area(poly: Polygon) -> float:
    """Área con signo (fórmula del lazo): positiva si los vértices van en
    sentido antihorario."""
    n = len(poly)
    return (
        sum(
            poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1]
            for i in range(n)
        )
        / 2
    )


def corner_waypoints(poly: Polygon, margin: float = CORNER_MARGIN) -> list[Point]:
    """Puntos de paso junto a las esquinas convexas de un polígono.

    Cada punto se desplaza `margin` hacia fuera, en la dirección que divide
    en dos el ángulo exterior. Las esquinas cóncavas se descartan: un camino
    más corto nunca gira en ellas.
    """
    ccw = signed_area(poly) > 0
    n = len(poly)
    waypoints = []
    for i in range(n):
        prev, cur, nxt = poly[i - 1], poly[i], poly[(i + 1) % n]
        turn = (cur[0] - prev[0]) * (nxt[1] - cur[1]) - (cur[1] - prev[1]) * (
            nxt[0] - cur[0]
        )
        if (turn > 0) != ccw:  # esquina cóncava
            continue
        # Normales exteriores de los dos lados que forman la esquina.
        normals = []
        for a, b in ((prev, cur), (cur, nxt)):
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            nx, ny = (dy / length, -dx / length) if ccw else (-dy / length, dx / length)
            normals.append((nx, ny))
        bx, by = normals[0][0] + normals[1][0], normals[0][1] + normals[1][1]
        norm = math.hypot(bx, by)
        waypoints.append((cur[0] + margin * bx / norm, cur[1] + margin * by / norm))
    return waypoints


def visible(a: Point, b: Point, obstacles: list[Polygon]) -> bool:
    """Indica si se puede volar en línea recta de a a b."""
    return not any(segment_crosses_polygon(a, b, poly) for poly in obstacles)


def build_visibility_graph(
    nodes: list[Point], obstacles: list[Polygon]
) -> list[list[tuple[int, float]]]:
    """Lista de adyacencia: une cada par de nodos que se ven entre sí."""
    graph: list[list[tuple[int, float]]] = [[] for _ in nodes]
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            if visible(nodes[i], nodes[j], obstacles):
                d = distance(nodes[i], nodes[j])
                graph[i].append((j, d))
                graph[j].append((i, d))
    return graph


def dijkstra(
    graph: list[list[tuple[int, float]]], source: int
) -> tuple[list[float], list[int]]:
    """Distancias mínimas desde source y predecesor de cada nodo en el camino."""
    dist = [math.inf] * len(graph)
    prev = [-1] * len(graph)
    dist[source] = 0.0
    heap = [(0.0, source)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue  # entrada antigua de la cola
        for v, w in graph[u]:
            if d + w < dist[v]:
                dist[v] = d + w
                prev[v] = u
                heapq.heappush(heap, (dist[v], v))
    return dist, prev


def _rebuild_path(prev: list[int], target: int) -> list[int]:
    path = [target]
    while prev[path[-1]] != -1:
        path.append(prev[path[-1]])
    return path[::-1]


def path_risk(path: list[Point], instance: Instance) -> float:
    """Riesgo de un camino: km dentro de cada zona sensible × su riesgo por km."""
    return sum(
        segment_length_in_circle(a, b, zone.center, zone.radius) * zone.risk
        for a, b in itertools.pairwise(path)
        for zone in instance.sensitive
    )


def path_energy(path: list[Point], instance: Instance) -> float:
    """Energía de batería de un camino recorrido en ese sentido.

    En cada tramo el consumo se multiplica por (1 − d·w), donde d es la
    dirección del tramo y w el viento: a favor gasta menos, en contra más.
    """
    wx, wy = instance.wind
    total = 0.0
    for a, b in itertools.pairwise(path):
        length = distance(a, b)
        if length == 0:
            continue
        dx, dy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        total += length * instance.consumption_per_km * (1 - (dx * wx + dy * wy))
    return total


@dataclass
class Network:
    """Costes de ir de cada punto clave a cada otro (matrices k × k)."""

    paths: list[list[list[Point]]]  # paths[i][j]: puntos del camino de i a j
    dist: list[list[float]]
    risk: list[list[float]]
    energy: list[list[float]]  # no simétrica: depende del viento

    @property
    def size(self) -> int:
        return len(self.dist)


def build_network(instance: Instance) -> Network:
    """Calcula los caminos y costes entre todos los puntos clave del mapa."""
    keys = instance.points
    for p in keys:
        if any(point_in_polygon(p, poly) for poly in instance.no_fly):
            raise ValueError(f"El punto {p} está dentro de una zona prohibida")

    corners = [w for poly in instance.no_fly for w in corner_waypoints(poly)]
    nodes = keys + corners
    graph = build_visibility_graph(nodes, instance.no_fly)

    k = len(keys)
    paths: list[list[list[Point]]] = [[[] for _ in range(k)] for _ in range(k)]
    dist = [[0.0] * k for _ in range(k)]
    risk = [[0.0] * k for _ in range(k)]
    energy = [[0.0] * k for _ in range(k)]
    for i in range(k):
        d, prev = dijkstra(graph, i)
        for j in range(k):
            if i == j:
                paths[i][j] = [keys[i]]
                continue
            if math.isinf(d[j]):
                raise ValueError(f"No hay camino entre los puntos {i} y {j}")
            path = [nodes[n] for n in _rebuild_path(prev, j)]
            paths[i][j] = path
            dist[i][j] = d[j]
            risk[i][j] = path_risk(path, instance)
            energy[i][j] = path_energy(path, instance)
    return Network(paths=paths, dist=dist, risk=risk, energy=energy)
