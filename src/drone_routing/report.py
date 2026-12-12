"""Texto para mostrar soluciones y frentes por pantalla."""

from collections.abc import Iterable

from drone_routing.evaluation import Solution


def format_solution(sol: Solution) -> str:
    route = " > ".join(map(str, sol.stops))
    return (
        f"  {sol.distance:7.2f} km  riesgo {sol.risk:6.2f}  "
        f"{sol.recharges} recarga(s)  {route}"
    )


def print_front(header: str, front: Iterable[Solution]) -> None:
    print(header)
    for sol in front:
        print(format_solution(sol))
