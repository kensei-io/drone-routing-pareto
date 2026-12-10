"""Ejecuta el recocido simulado sobre una instancia y muestra el frente.

Uso: uv run python -m drone_routing.metaheuristic data/instances/example.json --seed 1
"""

import argparse
from pathlib import Path

from drone_routing.instance import load_instance
from drone_routing.metaheuristic.solver import solve
from drone_routing.network import build_network


def main() -> None:
    parser = argparse.ArgumentParser(description="Recocido simulado multiobjetivo.")
    parser.add_argument("instance", type=Path, help="archivo .json de la instancia")
    parser.add_argument("--seed", type=int, default=0, help="semilla aleatoria")
    parser.add_argument(
        "--evaluations",
        type=int,
        help="rutas a evaluar en total (por defecto, 2000 por destino)",
    )
    args = parser.parse_args()

    instance = load_instance(args.instance)
    result = solve(build_network(instance), instance, args.seed, args.evaluations)

    print(
        f"{instance.name}: {len(result.front)} rutas en el frente "
        f"({result.evaluated} rutas evaluadas, {result.accepted} aceptadas, "
        f"semilla {result.seed}, {result.elapsed:.2f} s)"
    )
    for sol in result.front:
        route = " > ".join(map(str, sol.stops))
        print(
            f"  {sol.distance:7.2f} km  riesgo {sol.risk:6.2f}  "
            f"{sol.recharges} recarga(s)  {route}"
        )


if __name__ == "__main__":
    main()
