"""Generador de instancias aleatorias reproducibles.

Cada instancia es un mapa de 10 × 10 km con:

- zonas de exclusión: polígonos convexos que no se solapan;
- zonas sensibles: círculos con un riesgo por km entre 1 y 3;
- hub, destinos y estaciones fuera de las zonas de exclusión;
- viento con un módulo de hasta 0,3.

La batería se ajusta para que haga falta recargar. Se calcula una ruta
razonable con batería ilimitada (con la heurística geométrica) y la capacidad
se fija en una fracción de su longitud. Si con esa capacidad no hay ninguna
ruta factible, se aumenta un 10 % hasta que la haya.
"""

import argparse
import dataclasses
import math
import random
from pathlib import Path

from drone_routing.geometry import Point, Polygon, convex_hull, distance
from drone_routing.instance import Instance, SensitiveZone, save_instance
from drone_routing.network import build_network

MAP_SIZE = 10.0
NO_FLY_ZONES = 3
SENSITIVE_ZONES = 4
MARGIN = 0.3  # distancia mínima de un punto clave a una zona de exclusión
CAPACITY_FRACTION = 0.4  # batería = esta fracción de una ruta sin recargas


def _random_polygon(rng: random.Random, center: Point, radius: float) -> Polygon:
    """Polígono convexo con vértices repartidos alrededor de un círculo.

    Los ángulos se separan de forma regular con algo de ruido, para que el
    polígono no salga demasiado estrecho, y se toma la envolvente convexa.
    """
    sides = rng.randint(4, 7)
    offset = rng.uniform(0, 2 * math.pi)
    pts = []
    for k in range(sides):
        angle = offset + 2 * math.pi * k / sides + rng.uniform(-0.3, 0.3)
        r = radius * rng.uniform(0.75, 1.0)
        pts.append((center[0] + r * math.cos(angle), center[1] + r * math.sin(angle)))
    return [pts[i] for i in convex_hull(pts)]


def _no_fly_zones(rng: random.Random, count: int) -> list[tuple[Point, float, Polygon]]:
    """Zonas de exclusión separadas entre sí (centro, radio y polígono)."""
    zones: list[tuple[Point, float, Polygon]] = []
    while len(zones) < count:
        radius = rng.uniform(0.8, 1.5)
        center = (
            rng.uniform(radius + 0.5, MAP_SIZE - radius - 0.5),
            rng.uniform(radius + 0.5, MAP_SIZE - radius - 0.5),
        )
        if all(distance(center, c) > radius + r + 0.5 for c, r, _ in zones):
            zones.append((center, radius, _random_polygon(rng, center, radius)))
    return zones


def _free_points(
    rng: random.Random, count: int, zones: list[tuple[Point, float, Polygon]]
) -> list[Point]:
    """Puntos al azar a más de MARGIN del círculo que contiene cada polígono."""
    pts: list[Point] = []
    while len(pts) < count:
        p = (rng.uniform(0.3, MAP_SIZE - 0.3), rng.uniform(0.3, MAP_SIZE - 0.3))
        far_from_zones = all(distance(p, c) > r + MARGIN for c, r, _ in zones)
        far_from_points = all(distance(p, q) > 0.4 for q in pts)
        if far_from_zones and far_from_points:
            pts.append(p)
    return pts


def _fit_battery(instance: Instance) -> Instance:
    """Ajusta la batería para que haya recargas pero exista ruta factible."""
    from drone_routing import geo_heuristic  # evita una importación circular

    network = build_network(instance)
    unlimited = dataclasses.replace(instance, battery_capacity=math.inf)
    route = geo_heuristic.solve(network, unlimited).front[0]
    energy_per_km = instance.consumption_per_km
    capacity = round(CAPACITY_FRACTION * route.distance * energy_per_km, 1)
    while True:
        candidate = dataclasses.replace(instance, battery_capacity=capacity)
        if geo_heuristic.solve(network, candidate).front:
            return candidate
        capacity = round(capacity * 1.1, 1)


def generate_instance(n: int, seed: int, name: str | None = None) -> Instance:
    """Instancia con n destinos; con la misma semilla sale siempre la misma."""
    rng = random.Random(seed)
    zones = _no_fly_zones(rng, NO_FLY_ZONES)
    n_stations = max(2, n // 5)
    points = _free_points(rng, 1 + n + n_stations, zones)
    sensitive = [
        SensitiveZone(
            center=(rng.uniform(1, MAP_SIZE - 1), rng.uniform(1, MAP_SIZE - 1)),
            radius=round(rng.uniform(0.8, 1.6), 2),
            risk=round(rng.uniform(1, 3), 1),
        )
        for _ in range(SENSITIVE_ZONES)
    ]
    angle = rng.uniform(0, 2 * math.pi)
    speed = rng.uniform(0.05, 0.3)
    instance = Instance(
        name=name or f"n{n}",
        hub=points[0],
        destinations=points[1 : n + 1],
        stations=points[n + 1 :],
        no_fly=[poly for _, _, poly in zones],
        sensitive=sensitive,
        wind=(round(speed * math.cos(angle), 3), round(speed * math.sin(angle), 3)),
        battery_capacity=math.inf,
        consumption_per_km=1.0,
    )
    return _fit_battery(_rounded(instance))


def _rounded(instance: Instance) -> Instance:
    """Redondea las coordenadas para que el JSON sea legible."""

    def r(p: Point) -> Point:
        return (round(p[0], 2), round(p[1], 2))

    return dataclasses.replace(
        instance,
        hub=r(instance.hub),
        destinations=[r(p) for p in instance.destinations],
        stations=[r(p) for p in instance.stations],
        no_fly=[[r(p) for p in poly] for poly in instance.no_fly],
        sensitive=[
            dataclasses.replace(z, center=r(z.center)) for z in instance.sensitive
        ],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Genera instancias aleatorias.")
    parser.add_argument(
        "--sizes", type=int, nargs="+", default=[10, 15, 20, 25], help="valores de N"
    )
    parser.add_argument(
        "--seed", type=int, default=5, help="semilla base (la de N es esta + N)"
    )
    parser.add_argument(
        "--out", type=Path, default=Path("data/instances"), help="carpeta de salida"
    )
    args = parser.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    for n in args.sizes:
        instance = generate_instance(n, args.seed + n)
        path = args.out / f"{instance.name}.json"
        save_instance(instance, path)
        print(f"{path}: N = {n}, batería {instance.battery_capacity}")


if __name__ == "__main__":
    main()
