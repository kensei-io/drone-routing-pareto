"""Experimentos: tiempo, memoria y calidad del frente de cada método.

Para cada instancia y cada método:

- Tiempo: media y desviación de varias réplicas. El recocido cambia de
  semilla en cada réplica; los otros dos métodos son deterministas, así que
  las réplicas solo recogen la variación del tiempo. Si la ramificación y
  poda agota el límite de tiempo, no se repite, porque todas las réplicas
  durarían lo mismo.
- Memoria: pico medido con tracemalloc en una ejecución aparte, ya que
  tracemalloc ralentiza el programa y falsearía los tiempos.
- Calidad: hipervolumen y diversidad de cada frente. Los objetivos se
  normalizan con el ideal y el nadir de todos los frentes obtenidos en esa
  instancia por cualquier método, y el punto de referencia es (1.1, 1.1, 1.1).

Los resultados se guardan en un JSON y un CSV de resumen.
"""

import argparse
import csv
import json
import statistics
import time
import tracemalloc
from collections.abc import Callable
from pathlib import Path

from drone_routing import exact_bb, geo_heuristic, metaheuristic
from drone_routing.evaluation import Solution
from drone_routing.instance import Instance, load_instance
from drone_routing.network import Network, build_network
from drone_routing.pareto import diversity, hypervolume, normalize

REFERENCE = (1.1, 1.1, 1.1)
METHOD_NAMES = {
    "exact_bb": "Ramificación y poda",
    "geo_heuristic": "Heurística geométrica",
    "metaheuristic": "Recocido simulado",
}

Runner = Callable[[Network, Instance, int], tuple[list[Solution], bool]]


def runners(bb_time_limit: float) -> dict[str, Runner]:
    """Cada método como función (red, instancia, semilla) -> (frente, completo)."""

    def run_bb(net: Network, inst: Instance, seed: int) -> tuple[list[Solution], bool]:
        result = exact_bb.solve(net, inst, time_limit=bb_time_limit)
        return result.front, result.complete

    def run_geo(net: Network, inst: Instance, seed: int) -> tuple[list[Solution], bool]:
        return geo_heuristic.solve(net, inst).front, True

    def run_sa(net: Network, inst: Instance, seed: int) -> tuple[list[Solution], bool]:
        return metaheuristic.solve(net, inst, seed=seed).front, True

    return {"exact_bb": run_bb, "geo_heuristic": run_geo, "metaheuristic": run_sa}


def measure(
    run: Runner,
    network: Network,
    instance: Instance,
    replicas: int,
    deterministic: bool,
) -> dict:
    """Ejecuta un método varias veces y mide tiempo y memoria."""
    times, fronts, complete = [], [], True
    for seed in range(replicas):
        start = time.perf_counter()
        front, done = run(network, instance, seed)
        times.append(time.perf_counter() - start)
        fronts.append([list(s.objectives) for s in front])
        complete = complete and done
        if not done:
            break  # cortado por tiempo: repetirlo daría el mismo tiempo

    tracemalloc.start()
    run(network, instance, 0)
    _, peak = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    if deterministic:
        fronts = fronts[:1]  # todas las réplicas dan el mismo frente
    return {
        "times": times,
        "time_mean": statistics.mean(times),
        "time_std": statistics.stdev(times) if len(times) > 1 else 0.0,
        "peak_kib": peak / 1024,
        "complete": complete,
        "fronts": fronts,
    }


def add_quality(methods: dict[str, dict]) -> None:
    """Añade hipervolumen y diversidad con una normalización común."""
    points = [p for m in methods.values() for front in m["fronts"] for p in front]
    if not points:
        return
    ideal = tuple(min(p[i] for p in points) for i in range(3))
    nadir = tuple(max(p[i] for p in points) for i in range(3))
    for m in methods.values():
        normalized = [normalize(front, ideal, nadir) for front in m["fronts"]]
        m["hypervolume"] = [hypervolume(f, REFERENCE) for f in normalized]
        m["diversity"] = [diversity(f) for f in normalized]
        m["front_size"] = [len(f) for f in normalized]
        for key in ("hypervolume", "diversity", "front_size"):
            values = m[key]
            m[f"{key}_mean"] = statistics.mean(values)
            m[f"{key}_std"] = statistics.stdev(values) if len(values) > 1 else 0.0


def run_experiments(
    paths: list[Path], replicas: int = 5, bb_time_limit: float = 120.0
) -> dict:
    results = {
        "config": {
            "replicas": replicas,
            "bb_time_limit": bb_time_limit,
            "reference_point": REFERENCE,
        },
        "instances": [],
    }
    methods = runners(bb_time_limit)
    for path in paths:
        instance = load_instance(path)
        start = time.perf_counter()
        network = build_network(instance)
        network_time = time.perf_counter() - start

        entry = {
            "name": instance.name,
            "n": instance.n_destinations,
            "network_time": network_time,
            "methods": {},
        }
        for key, run in methods.items():
            print(f"{instance.name}: {METHOD_NAMES[key]}...", flush=True)
            deterministic = key != "metaheuristic"
            entry["methods"][key] = measure(
                run, network, instance, replicas, deterministic
            )
        add_quality(entry["methods"])
        results["instances"].append(entry)
    results["instances"].sort(key=lambda e: e["n"])
    return results


def write_summary(results: dict, path: Path) -> None:
    """CSV con una fila por instancia y método."""
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "instancia",
                "N",
                "metodo",
                "replicas",
                "tiempo_medio_s",
                "tiempo_desv_s",
                "memoria_pico_kib",
                "completo",
                "hipervolumen",
                "hipervolumen_desv",
                "diversidad",
                "tam_frente",
            ]
        )
        for e in results["instances"]:
            for key, m in e["methods"].items():
                writer.writerow(
                    [
                        e["name"],
                        e["n"],
                        key,
                        len(m["times"]),
                        f"{m['time_mean']:.4f}",
                        f"{m['time_std']:.4f}",
                        f"{m['peak_kib']:.1f}",
                        m["complete"],
                        f"{m.get('hypervolume_mean', 0):.4f}",
                        f"{m.get('hypervolume_std', 0):.4f}",
                        f"{m.get('diversity_mean', 0):.4f}",
                        f"{m.get('front_size_mean', 0):.1f}",
                    ]
                )


def main() -> None:
    parser = argparse.ArgumentParser(description="Experimentos con los tres métodos.")
    parser.add_argument("instances", type=Path, nargs="+", help="archivos .json")
    parser.add_argument("--replicas", type=int, default=5)
    parser.add_argument(
        "--bb-time-limit",
        type=float,
        default=120.0,
        help="segundos para la ramificación y poda",
    )
    parser.add_argument("--out", type=Path, default=Path("results"))
    args = parser.parse_args()

    results = run_experiments(args.instances, args.replicas, args.bb_time_limit)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "experiments.json").write_text(json.dumps(results, indent=2))
    write_summary(results, args.out / "summary.csv")
    print(f"Resultados en {args.out}/experiments.json y {args.out}/summary.csv")


if __name__ == "__main__":
    main()
