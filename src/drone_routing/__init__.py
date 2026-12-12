"""Planificación multiobjetivo de rutas de drones en entornos urbanos.

Punto de entrada único: resuelve una o varias instancias .json con los
métodos elegidos y muestra el frente de Pareto de cada uno.

    uv run drone-routing data/instances/n10.json
    uv run drone-routing data/instances/*.json --method metaheuristic --seed 3
"""

import argparse
from pathlib import Path


def main() -> None:
    from drone_routing import exact_bb, geo_heuristic, metaheuristic
    from drone_routing.drawing import plot_route
    from drone_routing.experiments import METHOD_NAMES
    from drone_routing.instance import load_instance
    from drone_routing.network import build_network
    from drone_routing.report import print_front

    parser = argparse.ArgumentParser(
        prog="drone-routing",
        description="Rutas de drones multiobjetivo: distancia, riesgo y recargas.",
    )
    parser.add_argument("instances", type=Path, nargs="+", help="archivos .json")
    parser.add_argument(
        "--method",
        choices=["all", *METHOD_NAMES],
        default="all",
        help="método a ejecutar (por defecto, los tres)",
    )
    parser.add_argument("--seed", type=int, default=0, help="semilla del recocido")
    parser.add_argument(
        "--time-limit",
        type=float,
        default=exact_bb.DEFAULT_TIME_LIMIT,
        help="segundos máximos para la ramificación y poda",
    )
    parser.add_argument(
        "--plot",
        type=Path,
        help="carpeta donde dibujar la ruta más corta del frente de cada método",
    )
    args = parser.parse_args()

    solvers = {
        "exact_bb": lambda net, inst: exact_bb.solve(net, inst, args.time_limit),
        "geo_heuristic": geo_heuristic.solve,
        "metaheuristic": lambda net, inst: metaheuristic.solve(net, inst, args.seed),
    }
    chosen = list(METHOD_NAMES) if args.method == "all" else [args.method]

    for path in args.instances:
        instance = load_instance(path)
        network = build_network(instance)
        for key in chosen:
            result = solvers[key](network, instance)
            note = "" if getattr(result, "complete", True) else ", cortado por tiempo"
            print_front(
                f"{instance.name} | {METHOD_NAMES[key]}: {len(result.front)} rutas "
                f"({result.elapsed:.2f} s{note})",
                result.front,
            )
            if args.plot and result.front:
                shortest = min(result.front, key=lambda s: s.distance)
                out = args.plot / f"{instance.name}_{key}.png"
                plot_route(instance, network, list(shortest.order), out)
        print()
