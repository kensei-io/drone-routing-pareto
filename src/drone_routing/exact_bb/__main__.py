"""Ejecuta la ramificación y poda sobre una instancia y muestra el frente.

Uso: uv run python -m drone_routing.exact_bb data/instances/example.json
"""

import argparse
from pathlib import Path

from drone_routing.exact_bb.solver import DEFAULT_TIME_LIMIT, solve
from drone_routing.instance import load_instance
from drone_routing.network import build_network


def main() -> None:
    parser = argparse.ArgumentParser(description="Ramificación y poda multiobjetivo.")
    parser.add_argument("instance", type=Path, help="archivo .json de la instancia")
    parser.add_argument(
        "--time-limit",
        type=float,
        default=DEFAULT_TIME_LIMIT,
        help=f"segundos máximos de búsqueda (por defecto {DEFAULT_TIME_LIMIT:g})",
    )
    args = parser.parse_args()

    instance = load_instance(args.instance)
    result = solve(build_network(instance), instance, args.time_limit)

    status = "completa" if result.complete else "cortada por tiempo"
    print(
        f"{instance.name}: {len(result.front)} rutas en el frente, búsqueda {status} "
        f"({result.nodes} nodos, {result.pruned} podas, {result.elapsed:.2f} s)"
    )
    for sol in result.front:
        route = " > ".join(map(str, sol.stops))
        print(
            f"  {sol.distance:7.2f} km  riesgo {sol.risk:6.2f}  "
            f"{sol.recharges} recarga(s)  {route}"
        )


if __name__ == "__main__":
    main()
