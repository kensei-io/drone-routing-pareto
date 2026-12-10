"""Formato de las instancias (archivos .json) y su carga en memoria."""

import json
from dataclasses import dataclass
from pathlib import Path

from drone_routing.geometry import Point, Polygon


@dataclass(frozen=True)
class SensitiveZone:
    """Zona sensible circular: se puede sobrevolar, pero acumula riesgo."""

    center: Point
    radius: float
    risk: float  # riesgo por kilómetro recorrido dentro de la zona


@dataclass(frozen=True)
class Instance:
    """Mapa del problema.

    Los puntos se numeran así en todo el proyecto:
    0 = hub, 1..N = destinos, N+1..N+S = estaciones de recarga.
    """

    name: str
    hub: Point
    destinations: list[Point]
    stations: list[Point]
    no_fly: list[Polygon]
    sensitive: list[SensitiveZone]
    wind: Point  # vector de viento (componentes entre -1 y 1)
    battery_capacity: float  # energía con la batería llena
    consumption_per_km: float  # energía por km sin viento

    @property
    def n_destinations(self) -> int:
        return len(self.destinations)

    @property
    def points(self) -> list[Point]:
        """Todos los puntos clave en el orden de numeración."""
        return [self.hub, *self.destinations, *self.stations]

    def station_ids(self) -> range:
        return range(
            self.n_destinations + 1, self.n_destinations + 1 + len(self.stations)
        )


def _point(raw) -> Point:
    return (float(raw[0]), float(raw[1]))


def load_instance(path: str | Path) -> Instance:
    """Lee una instancia desde un archivo .json."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return Instance(
        name=data["name"],
        hub=_point(data["hub"]),
        destinations=[_point(p) for p in data["destinations"]],
        stations=[_point(p) for p in data["stations"]],
        no_fly=[[_point(p) for p in poly] for poly in data["no_fly"]],
        sensitive=[
            SensitiveZone(_point(z["center"]), float(z["radius"]), float(z["risk"]))
            for z in data["sensitive"]
        ],
        wind=_point(data["wind"]),
        battery_capacity=float(data["battery"]["capacity"]),
        consumption_per_km=float(data["battery"]["consumption_per_km"]),
    )


def save_instance(instance: Instance, path: str | Path) -> None:
    """Guarda una instancia en un archivo .json legible."""
    data = {
        "name": instance.name,
        "hub": list(instance.hub),
        "destinations": [list(p) for p in instance.destinations],
        "stations": [list(p) for p in instance.stations],
        "no_fly": [[list(p) for p in poly] for poly in instance.no_fly],
        "sensitive": [
            {"center": list(z.center), "radius": z.radius, "risk": z.risk}
            for z in instance.sensitive
        ],
        "wind": list(instance.wind),
        "battery": {
            "capacity": instance.battery_capacity,
            "consumption_per_km": instance.consumption_per_km,
        },
    }
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
