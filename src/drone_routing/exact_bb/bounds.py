"""Cotas inferiores de lo que falta por recorrer desde una ruta parcial.

El dron está en el punto u y le quedan por visitar los destinos de pending,
para después volver al hub. Cada punto que falta tiene que recibir un tramo
de llegada y cada punto desde el que sale el dron, uno de salida, así que la
suma del tramo más barato que llega a cada uno (o que sale de cada uno) no
puede superar el coste real del resto de la ruta.

Los desvíos a recargar no rompen la cota de distancia ni la de energía: como
las distancias son caminos mínimos, ir de x a y pasando por una estación nunca
cuesta menos que ir directo. Con la energía pasa lo mismo, porque el viento
solo depende del desplazamiento neto entre x e y. El riesgo no cumple esa
propiedad (el camino por la estación puede esquivar una zona sensible), y por
eso en su cota las estaciones cuentan como posibles orígenes y destinos.
"""

import math
from collections.abc import Sequence

from drone_routing.instance import Instance
from drone_routing.network import Network

EPS = 1e-9

Matrix = Sequence[Sequence[float]]


def _in_out_bound(
    cost: Matrix, u: int, pending: Sequence[int], extra: Sequence[int] = ()
) -> float:
    """Máximo entre la cota por tramos de llegada y la de tramos de salida.

    extra son puntos intermedios (estaciones) que pueden hacer de origen o
    destino de un tramo además de los propios de la ruta.
    """
    if not pending:
        return cost[u][0]

    incoming = 0.0
    for v in [*pending, 0]:
        sources = [*pending, *extra] if v == 0 else [u, *pending, *extra]
        incoming += min(cost[x][v] for x in sources if x != v)

    outgoing = min(cost[u][y] for y in [*pending, *extra])
    for x in pending:
        outgoing += min(cost[x][y] for y in [*pending, 0, *extra] if y != x)

    return max(incoming, outgoing)


def lower_bound(
    u: int,
    pending: Sequence[int],
    battery: float,
    network: Network,
    instance: Instance,
) -> tuple[float, float, int]:
    """Cota inferior de (distancia, riesgo, recargas) para terminar la ruta."""
    stations = list(instance.station_ids())
    dist = _in_out_bound(network.dist, u, pending)
    risk = _in_out_bound(network.risk, u, pending, stations) if pending else 0.0
    if not pending:
        risk = network.risk[u][0]
        # El último tramo puede hacerse por una estación con menos riesgo.
        risk = min([risk, *(network.risk[u][s] + network.risk[s][0] for s in stations)])

    # Cada recarga da como mucho una batería llena.
    energy = _in_out_bound(network.energy, u, pending)
    missing = energy - battery
    recharges = 0
    if missing > EPS:
        recharges = math.ceil(missing / instance.battery_capacity - EPS)
    return (dist, risk, recharges)
