"""Evaluación de una ruta: distancia, riesgo y recargas.

Una ruta se representa por el orden de visita de los destinos (por ejemplo
[3, 1, 2]); el hub (0) al principio y al final se sobrentienden. Las paradas
de recarga no forman parte del orden: las decide la política de recarga al
recorrer la ruta.
"""

import itertools
import math
from dataclasses import dataclass

from drone_routing.instance import Instance
from drone_routing.network import Network

Objectives = tuple[float, float, int]  # (distancia, riesgo, recargas)

INFEASIBLE: Objectives = (math.inf, math.inf, 10**9)
EPS = 1e-9


@dataclass(frozen=True)
class Solution:
    """Una ruta evaluada."""

    order: tuple[int, ...]  # orden de visita de los destinos
    stops: tuple[int, ...]  # recorrido completo: hub, destinos y estaciones
    objectives: Objectives
    feasible: bool

    @property
    def distance(self) -> float:
        return self.objectives[0]

    @property
    def risk(self) -> float:
        return self.objectives[1]

    @property
    def recharges(self) -> int:
        return self.objectives[2]


def _reserve(node: int, network: Network, stations: range) -> float:
    """Energía mínima para llegar desde node a alguna estación."""
    return min((network.energy[node][s] for s in stations), default=math.inf)


def evaluate(
    order: list[int] | tuple[int, ...], network: Network, instance: Instance
) -> Solution:
    """Recorre la ruta y calcula sus tres objetivos.

    Política de recarga: el dron sale del hub con la batería llena y vuela
    directo al siguiente punto si, al llegar, le queda energía para alcanzar
    al menos una estación (o el hub si es el último tramo). Si no, se desvía
    por la estación que menos alarga ese tramo y recarga allí. Si no hay
    desvío posible pero llega directo, sigue sin margen; si tampoco, la ruta
    es infactible.
    """
    stations = instance.station_ids()
    capacity = instance.battery_capacity
    battery = capacity
    stops = [0]
    total_dist = total_risk = 0.0
    recharges = 0

    sequence = [0, *order, 0]
    for u, v in itertools.pairwise(sequence):
        last_leg = v == 0
        needed = network.energy[u][v] + (
            0.0 if last_leg else _reserve(v, network, stations)
        )
        if needed <= battery + EPS:
            battery -= network.energy[u][v]
            total_dist += network.dist[u][v]
            total_risk += network.risk[u][v]
            stops.append(v)
            continue

        # Desvío por la mejor estación alcanzable desde u que deje llegar a v.
        best = None
        for s in stations:
            if network.energy[u][s] > battery + EPS:
                continue
            after = capacity - network.energy[s][v]
            if after < (0.0 if last_leg else _reserve(v, network, stations)) - EPS:
                continue
            detour = network.dist[u][s] + network.dist[s][v]
            if best is None or detour < best[0]:
                best = (detour, s)
        if best is None:
            if network.energy[u][v] <= battery + EPS:
                # Sin desvío posible pero llega directo: se sigue sin reserva.
                battery -= network.energy[u][v]
                total_dist += network.dist[u][v]
                total_risk += network.risk[u][v]
                stops.append(v)
                continue
            return Solution(tuple(order), tuple(stops), INFEASIBLE, feasible=False)

        s = best[1]
        total_dist += network.dist[u][s] + network.dist[s][v]
        total_risk += network.risk[u][s] + network.risk[s][v]
        battery = capacity - network.energy[s][v]
        recharges += 1
        stops.extend([s, v])

    return Solution(
        tuple(order), tuple(stops), (total_dist, total_risk, recharges), feasible=True
    )
