"""Primitivas geométricas en el plano: orientación, intersección de segmentos,
punto en polígono y longitud de un segmento dentro de un círculo.

Todas las funciones trabajan con puntos (x, y) como tuplas de floats.
"""

import itertools
import math

Point = tuple[float, float]
Polygon = list[Point]

EPS = 1e-9


def distance(a: Point, b: Point) -> float:
    """Distancia euclídea entre dos puntos."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def cross(o: Point, a: Point, b: Point) -> float:
    """Producto vectorial (a - o) × (b - o).

    > 0 si o → a → b gira a la izquierda, < 0 si gira a la derecha,
    0 si los tres puntos están alineados.
    """
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def orientation(o: Point, a: Point, b: Point) -> int:
    """Signo del producto vectorial: 1 (izquierda), -1 (derecha) o 0 (alineados)."""
    value = cross(o, a, b)
    if value > EPS:
        return 1
    if value < -EPS:
        return -1
    return 0


def on_segment(p: Point, q: Point, r: Point) -> bool:
    """Indica si q está sobre el segmento pr, sabiendo que p, q y r están alineados."""
    return (
        min(p[0], r[0]) - EPS <= q[0] <= max(p[0], r[0]) + EPS
        and min(p[1], r[1]) - EPS <= q[1] <= max(p[1], r[1]) + EPS
    )


def segments_intersect(p1: Point, p2: Point, q1: Point, q2: Point) -> bool:
    """Indica si los segmentos p1p2 y q1q2 se cortan o se tocan.

    Es el test clásico con cuatro orientaciones: se cortan si cada segmento
    deja los extremos del otro a lados opuestos, más los casos de puntos
    alineados que caen sobre el otro segmento.
    """
    d1 = orientation(q1, q2, p1)
    d2 = orientation(q1, q2, p2)
    d3 = orientation(p1, p2, q1)
    d4 = orientation(p1, p2, q2)

    if d1 * d2 < 0 and d3 * d4 < 0:
        return True
    return (
        (d1 == 0 and on_segment(q1, p1, q2))
        or (d2 == 0 and on_segment(q1, p2, q2))
        or (d3 == 0 and on_segment(p1, q1, p2))
        or (d4 == 0 and on_segment(p1, q2, p2))
    )


def point_in_polygon(pt: Point, poly: Polygon) -> bool:
    """Indica si pt está estrictamente dentro del polígono (el borde no cuenta).

    Usa el método del rayo: se lanza un rayo horizontal hacia la derecha y se
    cuentan los cruces con los lados; un número impar significa dentro.
    """
    n = len(poly)
    for i in range(n):  # sobre el borde: se considera fuera
        a, b = poly[i], poly[(i + 1) % n]
        if orientation(a, b, pt) == 0 and on_segment(a, pt, b):
            return False

    inside = False
    x, y = pt
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def _segment_params(a: Point, b: Point, p: Point, q: Point) -> list[float]:
    """Parámetros t ∈ [0, 1] en los que el segmento ab toca el segmento pq."""
    if not segments_intersect(a, b, p, q):
        return []
    dx, dy = b[0] - a[0], b[1] - a[1]
    ex, ey = q[0] - p[0], q[1] - p[1]
    denom = dx * ey - dy * ex
    length2 = dx * dx + dy * dy
    if abs(denom) > EPS:  # no paralelos: un único punto de corte
        t = ((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / denom
        return [min(1.0, max(0.0, t))]
    # Paralelos y solapados: se devuelven las proyecciones de p y q sobre ab.
    params = []
    for point in (p, q):
        t = ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / length2
        if -EPS <= t <= 1 + EPS:
            params.append(min(1.0, max(0.0, t)))
    return params


def segment_crosses_polygon(a: Point, b: Point, poly: Polygon) -> bool:
    """Indica si el segmento ab pasa por el interior del polígono.

    Recorrer el borde o tocar un vértice está permitido; atravesar no.
    Se buscan los puntos en que ab toca el borde, se divide ab en tramos y
    se comprueba si el punto medio de algún tramo queda dentro.
    """
    if distance(a, b) < EPS:
        return point_in_polygon(a, poly)
    params = {0.0, 1.0}
    n = len(poly)
    for i in range(n):
        params.update(_segment_params(a, b, poly[i], poly[(i + 1) % n]))
    ordered = sorted(params)
    for t0, t1 in itertools.pairwise(ordered):
        if t1 - t0 < EPS:
            continue
        tm = (t0 + t1) / 2
        mid = (a[0] + tm * (b[0] - a[0]), a[1] + tm * (b[1] - a[1]))
        if point_in_polygon(mid, poly):
            return True
    return False


def segment_length_in_circle(a: Point, b: Point, center: Point, radius: float) -> float:
    """Longitud del tramo del segmento ab que queda dentro de un círculo.

    Se resuelve |a + t·(b − a) − c|² = r² y se recorta el intervalo a [0, 1].
    """
    dx, dy = b[0] - a[0], b[1] - a[1]
    fx, fy = a[0] - center[0], a[1] - center[1]
    qa = dx * dx + dy * dy
    if qa < EPS:
        return 0.0
    qb = 2 * (fx * dx + fy * dy)
    qc = fx * fx + fy * fy - radius * radius
    disc = qb * qb - 4 * qa * qc
    if disc <= 0:
        return 0.0
    root = math.sqrt(disc)
    t1 = max(0.0, (-qb - root) / (2 * qa))
    t2 = min(1.0, (-qb + root) / (2 * qa))
    if t2 <= t1:
        return 0.0
    return (t2 - t1) * math.sqrt(qa)


def convex_hull(points: list[Point]) -> list[int]:
    """Envolvente convexa por cadena monótona de Andrew, en O(n log n).

    Devuelve los índices de los vértices en sentido antihorario. Los puntos
    alineados sobre un lado de la envolvente no se incluyen.
    """
    idx = sorted(range(len(points)), key=lambda i: points[i])
    if len(idx) <= 2:
        return idx

    def half(order: list[int]) -> list[int]:
        chain: list[int] = []
        for i in order:
            while (
                len(chain) >= 2
                and cross(points[chain[-2]], points[chain[-1]], points[i]) <= EPS
            ):
                chain.pop()
            chain.append(i)
        return chain

    lower = half(idx)
    upper = half(idx[::-1])
    return lower[:-1] + upper[:-1]
