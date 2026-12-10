"""Recocido simulado multiobjetivo.

Se lanzan varias cadenas de recocido, cada una con su propio vector de pesos
sobre (distancia, riesgo, recargas). Cada cadena minimiza la suma ponderada
de los objetivos normalizados con el criterio de Metropolis: un vecino peor
se acepta con probabilidad exp(-delta / T), y T baja de forma geométrica.
Los pesos hacen que cada cadena explore una zona distinta del frente.

Todas las rutas factibles que se evalúan pasan por un archivo de Pareto
común. Si el archivo supera su tamaño máximo, se eliminan las soluciones con
menor distancia de crowding, que son las de las zonas más pobladas.
"""

import math
import random
import time
from dataclasses import dataclass

from drone_routing.evaluation import Solution, evaluate
from drone_routing.geo_heuristic.solver import weight_grid
from drone_routing.instance import Instance
from drone_routing.metaheuristic.moves import random_neighbor
from drone_routing.network import Network
from drone_routing.pareto import ParetoArchive, crowding_distance

ARCHIVE_SIZE = 100
EVALUATIONS_PER_DESTINATION = 2000
INITIAL_ACCEPTANCE = 0.8  # probabilidad de aceptar un empeoramiento medio al inicio
FINAL_TEMPERATURE_RATIO = 1e-3  # T final = T inicial × este factor


@dataclass
class SAResult:
    """Resultado de una ejecución del recocido."""

    front: list[Solution]
    evaluated: int  # rutas evaluadas
    accepted: int  # movimientos aceptados
    elapsed: float  # segundos
    seed: int


def objective_scales(network: Network, instance: Instance) -> tuple[float, ...]:
    """Valor típico de cada objetivo en una ruta, para normalizarlos.

    Se estima con el coste medio de un tramo multiplicado por los tramos de
    la ruta (N + 1). Para las recargas se usa la energía de esa ruta típica
    dividida por la batería.
    """
    k = network.size
    legs = instance.n_destinations + 1

    def mean(m: list[list[float]]) -> float:
        values = [m[i][j] for i in range(k) for j in range(k) if i != j]
        return sum(values) / len(values) if values else 0.0

    dist = mean(network.dist) * legs or 1.0
    risk = mean(network.risk) * legs or 1.0
    recharges = max(1.0, mean(network.energy) * legs / instance.battery_capacity)
    return (dist, risk, recharges)


def _trim(archive: ParetoArchive, max_size: int) -> None:
    """Deja el archivo en max_size quitando las soluciones más apiñadas."""
    while len(archive) > max_size:
        crowd = crowding_distance(archive.objectives())
        worst = min(range(len(crowd)), key=crowd.__getitem__)
        archive.entries.pop(worst)


def solve(
    network: Network,
    instance: Instance,
    seed: int = 0,
    evaluations: int | None = None,
    steps: int = 2,
) -> SAResult:
    """Aproxima el frente de Pareto con recocido simulado multiobjetivo.

    evaluations es el presupuesto total de rutas evaluadas, repartido entre
    las cadenas (por defecto, EVALUATIONS_PER_DESTINATION × N). Con la misma
    semilla el resultado es siempre el mismo.
    """
    start = time.perf_counter()
    rng = random.Random(seed)
    n = instance.n_destinations
    if evaluations is None:
        evaluations = EVALUATIONS_PER_DESTINATION * n

    scales = objective_scales(network, instance)
    archive = ParetoArchive()
    weights_list = weight_grid(steps)
    per_chain = max(1, evaluations // len(weights_list))
    evaluated = accepted = 0

    def score(sol: Solution, weights: tuple[float, ...]) -> float:
        if not sol.feasible:
            return math.inf
        return sum(
            w * o / s for w, o, s in zip(weights, sol.objectives, scales, strict=True)
        )

    def run_eval(order: list[int]) -> Solution:
        nonlocal evaluated
        evaluated += 1
        sol = evaluate(order, network, instance)
        if sol.feasible and archive.add(sol.objectives, sol):
            _trim(archive, ARCHIVE_SIZE)
        return sol

    for weights in weights_list:
        current = list(range(1, n + 1))
        rng.shuffle(current)
        current_sol = run_eval(current)
        current_score = score(current_sol, weights)

        # Temperatura inicial: que un empeoramiento medio se acepte con
        # probabilidad INITIAL_ACCEPTANCE. Se estima con unos vecinos al azar.
        sample = [
            score(run_eval(random_neighbor(current, rng)), weights) for _ in range(20)
        ]
        worse = [
            s - current_score for s in sample if math.isfinite(s) and s > current_score
        ]
        mean_worse = sum(worse) / len(worse) if worse else 0.1
        t0 = -mean_worse / math.log(INITIAL_ACCEPTANCE)
        iterations = max(1, per_chain - 21)
        alpha = FINAL_TEMPERATURE_RATIO ** (1 / iterations)

        temperature = t0
        for _ in range(iterations):
            candidate = random_neighbor(current, rng)
            cand_score = score(run_eval(candidate), weights)
            delta = cand_score - current_score
            if (
                math.isinf(current_score)  # aún sin ruta factible: se pasea
                or delta <= 0
                or (
                    math.isfinite(delta)
                    and rng.random() < math.exp(-delta / temperature)
                )
            ):
                current, current_score = candidate, cand_score
                accepted += 1
            temperature *= alpha

    front = sorted(archive.solutions(), key=lambda s: s.objectives)
    return SAResult(
        front=front,
        evaluated=evaluated,
        accepted=accepted,
        elapsed=time.perf_counter() - start,
        seed=seed,
    )
