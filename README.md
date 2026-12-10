# Rutas de drones multiobjetivo

**Actividad 2 · Diseño Avanzado de Algoritmos · UNIPRO**

Planificación de la ruta de reparto de un dron: sale de un almacén central, visita
todos los puntos de entrega una sola vez y vuelve, sin atravesar zonas prohibidas.
Se buscan rutas que minimicen a la vez la **distancia**, el **riesgo** al sobrevolar
zonas sensibles y el número de **recargas** de batería.

Se comparan tres enfoques: ramificación y poda (`exact_bb/`), una heurística
geométrica (`geo_heuristic/`) y recocido simulado (`metaheuristic/`).

> En desarrollo.

## Requisitos

- [uv](https://docs.astral.sh/uv/) (instala Python 3.15 y las dependencias)

## Uso

Cada método se ejecuta sobre una instancia y muestra su frente de Pareto:

```bash
uv run python -m drone_routing.exact_bb data/instances/example.json       # ramificación y poda
uv run python -m drone_routing.geo_heuristic data/instances/example.json  # heurística geométrica
```

## Tests

```bash
uv run pytest
```
