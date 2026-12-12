"""Evaluación de una ruta: distancia, riesgo y recargas.

Una ruta se representa por el orden de visita de los destinos (por ejemplo
[3, 1, 2]); el hub (0) al principio y al final se sobrentienden. Las paradas
de recarga no forman parte del orden: las decide la política de recarga al
recorrer la ruta.

La ruta se recorre tramo a tramo con advance(), que solo depende de lo ya
recorrido. Así la ramificación y poda puede evaluar rutas parciales con las
mismas reglas que se usan para una ruta completa.
"""

import math
from dataclasses import dataclass, replace

from drone_routing.instance import Instance
from drone_routing.network import Network

Objectives = tuple[float, float, int]  # (distancia, riesgo, recargas)

INFEASIBLE: Objectives = (math.inf, math.inf, 10**9)
EPS = 1e-9
DECIMALS = 6  # los objetivos se redondean para que dos rutas con el mismo
# coste no cuenten como distintas por errores de coma flotante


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


@dataclass(frozen=True)
class RouteState:
    """Situación del dron tras recorrer parte de una ruta."""

    node: int  # punto en el que está
    battery: float  # energía que le queda
    distance: float = 0.0
    risk: float = 0.0
    recharges: int = 0
    stops: tuple[int, ...] = (0,)

    @property
    def objectives(self) -> Objectives:
        return (self.distance, self.risk, self.recharges)


def start_state(instance: Instance) -> RouteState:
    """El dron en el hub con la batería llena."""
    return RouteState(node=0, battery=instance.battery_capacity)


def advance(
    state: RouteState, v: int, network: Network, instance: Instance
) -> RouteState | None:
    """Vuela desde state.node hasta v aplicando la política de recarga.

    El dron va directo si, al llegar, le queda energía para alcanzar al menos
    una estación (en el último tramo, hacia el hub, no se exige esa reserva).
    Si no, se desvía por la estación que menos alarga el tramo y recarga allí.
    Si no hay desvío posible pero llega directo, sigue sin margen. Devuelve
    None si no puede llegar a v.
    """
    u = state.node
    stations = instance.station_ids()
    capacity = instance.battery_capacity
    reserve = 0.0 if v == 0 else _reserve(v, network, stations)

    if network.energy[u][v] + reserve <= state.battery + EPS:
        return _fly(state, v, network, state.battery - network.energy[u][v])

    # Desvío por la mejor estación alcanzable desde u que deje llegar a v.
    best = None
    for s in stations:
        if network.energy[u][s] > state.battery + EPS:
            continue
        if capacity - network.energy[s][v] < reserve - EPS:
            continue
        detour = network.dist[u][s] + network.dist[s][v]
        if best is None or detour < best[0]:
            best = (detour, s)

    if best is None:
        if network.energy[u][v] <= state.battery + EPS:
            # Sin desvío posible pero llega directo: se sigue sin reserva.
            return _fly(state, v, network, state.battery - network.energy[u][v])
        return None

    s = best[1]
    at_station = _fly(state, s, network, capacity)
    at_station = replace(at_station, recharges=state.recharges + 1)
    return _fly(at_station, v, network, capacity - network.energy[s][v])


def _fly(state: RouteState, v: int, network: Network, battery: float) -> RouteState:
    """Suma el tramo state.node -> v y deja al dron en v con esa batería."""
    u = state.node
    return replace(
        state,
        node=v,
        battery=battery,
        distance=state.distance + network.dist[u][v],
        risk=state.risk + network.risk[u][v],
        stops=(*state.stops, v),
    )


def evaluate(
    order: list[int] | tuple[int, ...], network: Network, instance: Instance
) -> Solution:
    """Recorre la ruta completa (hub, destinos en ese orden, hub)."""
    state = start_state(instance)
    for v in [*order, 0]:
        state = advance(state, v, network, instance)
        if state is None:
            return Solution(tuple(order), (), INFEASIBLE, feasible=False)
    return finish(order, state)


def finish(order: list[int] | tuple[int, ...], state: RouteState) -> Solution:
    """Solución de una ruta ya cerrada en el hub, con objetivos redondeados."""
    distance, risk, recharges = state.objectives
    objectives = (round(distance, DECIMALS), round(risk, DECIMALS), recharges)
    return Solution(tuple(order), state.stops, objectives, feasible=True)
